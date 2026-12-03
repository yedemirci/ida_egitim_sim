"""BuoyMap — Duba hafiza haritasi (KTR §3.2 mission/, Plan §9).

Aday + Onayli iki listeli N-of-M dogrulama + K1 softened merge + K2
persistence-LOS + K3 aggressive post-merge + cift-yonlu supheli flag.

Eski yer: gorev1_otonom.py satir 116-329.
Tasarim detayi: zany-crafting-dragonfly.md §9 (persistent phantom kok cozumu).
"""
import math
from dataclasses import dataclass

from common.geodetic import gps_distance


@dataclass
class Buoy:
    id: int
    lat: float
    lon: float
    color: str           # 'yellow' (engel) | 'orange' (koridor)
    count: int           # kac frame'de gorulduyse
    first_seen: float
    last_seen: float
    los_miss_count: int = 0   # K2: LOS-yes-detection-no sayaci
    suspicious: bool = False  # K2/K3 flag: persistence dusuk veya izole
    statik: bool = False      # T2: turuncu duvar (statik landmark) -> LOS-purge
                              # ve zayif-onay purge MUAF. Sari engel dinamik (False).
    sol_oy: int = 0           # v6: SABİT-GN ekseni SOL duvar oy sayısı (majority-vote latch)
    sag_oy: int = 0           # v6: SABİT-GN ekseni SAG duvar oy sayısı (latch)
                              # → kimlik-bazlı kalıcı sınıf; tekne kayınca sol/sağ FLIP olmaz
                              #   (koridor-fit flicker'ının kaynağı bu flip'ti).


class BuoyMap:
    # Onaylama / merge eshikleri
    CONFIRM_N = 2                # Faz 7: 3->2 ayri frame onay (KTR §5.2 erken
                                 # APF beslemesi; ~50-100ms daha hizli confirmed)
    MERGE_DIST = 3.0             # m, CONFIRMED listede ayni renkten EMA merge
    CANDIDATE_MERGE_DIST = 4.8   # K1: ADAY listede softened merge (jitter absorbe)
    CONFIRMED_NEAR_DIST = 4.8    # K1: yeni aday acilirken CONFIRMED yakinlik check

    # TTL / temizlik
    CANDIDATE_TTL = 4.0          # s, aday yasam suresi
    EVICT_DISTANCE = 200.0       # m, bottan uzak onaylilari sil
    PURGE_COUNT = 3              # zayif onayli purge esigi (count<bu + cok eski)
    PURGE_UNSEEN = 60.0          # s, zayif onayli unutulma esigi

    # K2: Persistence
    PERSISTENCE_LOS_WINDOW = 5.0
    PERSISTENCE_LOS_MISSES = 2
    FOV_HALF_RAD = 0.9599         # HFOV/2 = 55°
    LOS_MIN_DIST = 1.5
    LOS_MAX_DIST = 30.0

    # K3: Aggressive post-merge + izole supheli flag
    POST_MERGE_DIST = 2.5
    ISOLATION_DIST = 30.0

    def __init__(self):
        self.confirmed: list = []
        self.candidates: list = []
        self._next_id = 1

    def _ema_update(self, b: Buoy, lat: float, lon: float, now: float):
        """Adaptif EMA: count arttikca yeni gozlem agirligi azalir."""
        alpha = 1.0 / (b.count + 1)
        b.lat = b.lat * (1 - alpha) + lat * alpha
        b.lon = b.lon * (1 - alpha) + lon * alpha
        b.last_seen = now
        b.count += 1

    def observe(self, lat: float, lon: float, color: str, now: float):
        """Tek bir gozlem isle (CONFIRM_N=3, fast_confirm yok)."""
        # 1) ONAYLI'da ayni renkten MERGE_DIST icindeyse: EMA guncelle
        for b in self.confirmed:
            if b.color != color:
                continue
            d = gps_distance(b.lat, b.lon, lat, lon)
            if d < self.MERGE_DIST:
                old_lat, old_lon = b.lat, b.lon
                self._ema_update(b, lat, lon, now)
                # T2: turuncu = statik duvar (LOS-purge muaf), sari = dinamik.
                b.statik = (color == 'orange')
                shift = gps_distance(old_lat, old_lon, b.lat, b.lon)
                return {'action': 'merge_confirmed', 'id': b.id, 'count': b.count,
                        'shift': shift, 'color': color}

        # 1b) K1: ONAYLI'da CONFIRMED_NEAR_DIST (softened 4.8m) icinde varsa
        # yeni aday acma — confirmed dubaya yakin paraziti absorbe et.
        for b in self.confirmed:
            if b.color != color:
                continue
            d = gps_distance(b.lat, b.lon, lat, lon)
            if d < self.CONFIRMED_NEAR_DIST:
                b.last_seen = now
                b.statik = (color == 'orange')  # T2
                return {'action': 'absorbed_by_confirmed', 'id': b.id,
                        'color': color}

        # 2) ADAY'da ayni renkten CANDIDATE_MERGE_DIST (softened 4.8m) icindeyse:
        # count++ ve gerekirse terfi
        for c in self.candidates:
            if c.color != color:
                continue
            d = gps_distance(c.lat, c.lon, lat, lon)
            if d < self.CANDIDATE_MERGE_DIST:
                self._ema_update(c, lat, lon, now)
                c.statik = (color == 'orange')  # T2
                if c.count >= self.CONFIRM_N:
                    self.candidates.remove(c)
                    self.confirmed.append(c)
                    return {'action': 'promoted', 'id': c.id, 'count': c.count,
                            'color': color}
                return {'action': 'candidate_update', 'id': c.id, 'count': c.count,
                        'color': color}

        # 3) Yeni aday
        b = Buoy(id=self._next_id, lat=lat, lon=lon, color=color,
                 count=1, first_seen=now, last_seen=now,
                 statik=(color == 'orange'))  # T2
        self._next_id += 1
        self.candidates.append(b)
        return {'action': 'new_candidate', 'id': b.id, 'count': 1, 'color': color}

    def cleanup(self, now: float, bot_lat: float = None, bot_lon: float = None,
                bot_heading: float = None):
        """TTL temizligi + persistence (K2) + aggressive post-merge (K3) + izole flag (K3)."""
        self.candidates = [c for c in self.candidates
                           if now - c.last_seen < self.CANDIDATE_TTL]
        if bot_lat is not None and bot_lon is not None:
            # T2/defect C: STATİK turuncu duvar EVICT_DISTANCE'tan da MUAF.
            # Bot GN4→GN5 (141m) ilerlerken geçilmiş duvarlar 200m'ye yaklaşır;
            # statik değilse silinip costmap/koridor delivereable'ı bozulurdu.
            # Statik duvarlar KoridorModeli'nde zaten FORWARD penceresiyle (−3..30m)
            # filtrelendiği için uzaktaki kayıt modeli bozmaz, yalnız haritada kalır.
            self.confirmed = [b for b in self.confirmed
                              if b.statik
                              or gps_distance(b.lat, b.lon, bot_lat, bot_lon)
                              < self.EVICT_DISTANCE]
        # T2: statik turuncu duvar zayif-onay (PURGE_UNSEEN) silmesinden MUAF —
        # geçilmiş duvar FOV dışında kalsa da costmap/koridor için korunur.
        self.confirmed = [b for b in self.confirmed
                          if b.statik or not (b.count < self.PURGE_COUNT
                                  and now - b.last_seen > self.PURGE_UNSEEN)]
        self._post_merge_confirmed()
        if bot_lat is not None and bot_lon is not None and bot_heading is not None:
            self._update_los_misses(now, bot_lat, bot_lon, bot_heading)
        # T2: statik turuncu LOS-purge MUAF (los_miss_count zaten 0 tutulur;
        # ek güvence olarak filtrede de açıkça korunur).
        self.confirmed = [b for b in self.confirmed
                          if b.statik or b.los_miss_count < self.PERSISTENCE_LOS_MISSES]
        self._flag_suspicious()

    def _update_los_misses(self, now, bot_lat, bot_lon, bot_heading):
        """Tekne FOV koni icindeyse + son PERSISTENCE_LOS_WINDOW sn'de gozlem
        yoksa miss_count++. Aksi takdirde miss_count=0."""
        cos_lat = math.cos(math.radians(bot_lat))
        for b in self.confirmed:
            # T2: statik turuncu duvar ASLA LOS-miss biriktirmez. Geçilmiş duvar
            # FOV dışına çıkınca 'phantom' sanılıp purge edilmesi engellenir.
            if b.statik:
                b.los_miss_count = 0
                continue
            de = (b.lon - bot_lon) * 111000.0 * cos_lat
            dn = (b.lat - bot_lat) * 111000.0
            dist = math.hypot(de, dn)
            if dist < self.LOS_MIN_DIST or dist > self.LOS_MAX_DIST:
                continue
            buoy_angle = math.atan2(dn, de)
            dh = buoy_angle - bot_heading
            while dh > math.pi:
                dh -= 2 * math.pi
            while dh < -math.pi:
                dh += 2 * math.pi
            in_fov = abs(dh) < self.FOV_HALF_RAD
            if in_fov:
                if now - b.last_seen > self.PERSISTENCE_LOS_WINDOW:
                    b.los_miss_count += 1
                else:
                    b.los_miss_count = 0

    def _flag_suspicious(self):
        """K3: Izole supheli flag (ayni renkten en yakin komsu uzak)."""
        for b in self.confirmed:
            b.suspicious = False
        if len(self.confirmed) < 2:
            return
        for i, a in enumerate(self.confirmed):
            min_d = float('inf')
            for j, c in enumerate(self.confirmed):
                if i == j or c.color != a.color:
                    continue
                d = gps_distance(a.lat, a.lon, c.lat, c.lon)
                if d < min_d:
                    min_d = d
            if min_d > self.ISOLATION_DIST:
                a.suspicious = True

    def _post_merge_confirmed(self):
        """K3: Onayli listede ayni renkten POST_MERGE_DIST=2.5m icindeki
        ikizleri birlestir (her cleanup tikinde = 1s)."""
        i = 0
        while i < len(self.confirmed):
            a = self.confirmed[i]
            j = i + 1
            while j < len(self.confirmed):
                b = self.confirmed[j]
                if a.color == b.color:
                    d = gps_distance(a.lat, a.lon, b.lat, b.lon)
                    if d < self.POST_MERGE_DIST:
                        total = a.count + b.count
                        a.lat = (a.lat * a.count + b.lat * b.count) / total
                        a.lon = (a.lon * a.count + b.lon * b.count) / total
                        a.count = total
                        a.first_seen = min(a.first_seen, b.first_seen)
                        a.last_seen = max(a.last_seen, b.last_seen)
                        a.los_miss_count = min(a.los_miss_count, b.los_miss_count)
                        a.statik = a.statik or b.statik  # T2: statiklik korunur
                        self.confirmed.pop(j)
                        continue
                j += 1
            i += 1

    def get_obstacles(self):
        """P2 engel kacinmasi icin onayli sari dubalar."""
        return [b for b in self.confirmed if b.color == 'yellow']

    def get_corridor_buoys(self):
        """P1 koridor takibinde kor-nokta destek icin onayli turuncu dubalar."""
        return [b for b in self.confirmed if b.color == 'orange']

    def get_stats(self):
        yellow_n = sum(1 for b in self.confirmed if b.color == 'yellow')
        orange_n = sum(1 for b in self.confirmed if b.color == 'orange')
        susp_n = sum(1 for b in self.confirmed if b.suspicious)
        statik_n = sum(1 for b in self.confirmed if b.statik)
        return {
            'confirmed_total': len(self.confirmed),
            'confirmed_yellow': yellow_n,
            'confirmed_orange': orange_n,
            'candidates': len(self.candidates),
            'suspicious': susp_n,
            'statik': statik_n,   # T2 (additive): LOS-purge muaf statik landmark
        }


# ---------------------------------------------------------------------------
# SMOKE TEST (PURE — math + common.geodetic, ROS yok). `python3 -m mission.obstacle_map`
# T2 kok cozumu dogrulamasi: statik turuncu duvar FOV-disi/gozlemsiz kalsa da
# purge EDILMEZ; dinamik sari phantom gorulmezse purge EDILIR.
# ---------------------------------------------------------------------------
if __name__ == '__main__':
    import sys

    M_PER_DEG = 111000.0

    def _ileri_gps(bot_lat, bot_lon, de_m, dn_m):
        """ENU (de=dogu, dn=kuzey) ofsetinden GPS uret (cos_lat~1, lat~0)."""
        cos_lat = math.cos(math.radians(bot_lat))
        return (bot_lat + dn_m / M_PER_DEG,
                bot_lon + de_m / (M_PER_DEG * cos_lat))

    BOT_LAT, BOT_LON = 0.0, 0.0
    BOT_HEAD = math.pi / 2.0          # kuzeye bakiyor (ENU: 0=Dogu, pi/2=Kuzey)

    # Iki duba da FOV koni icinde, ~15m ileride (LOS penceresinde):
    orange_lat, orange_lon = _ileri_gps(BOT_LAT, BOT_LON, 0.0, 15.0)   # tam onde
    yellow_lat, yellow_lon = _ileri_gps(BOT_LAT, BOT_LON, 1.0, 15.0)   # hafif sagda

    m = BuoyMap()
    gecti = True

    def _kontrol(ad, kosul):
        global gecti
        durum = 'PASS' if kosul else 'FAIL'
        if not kosul:
            gecti = False
        print(f"  [{durum}] {ad}")

    # --- Onaylama (CONFIRM_N=2): her dubayi 2 frame gozlemle ---
    m.observe(orange_lat, orange_lon, 'orange', 0.0)
    r_o = m.observe(orange_lat, orange_lon, 'orange', 0.1)   # -> promoted
    m.observe(yellow_lat, yellow_lon, 'yellow', 0.2)
    r_y = m.observe(yellow_lat, yellow_lon, 'yellow', 0.3)   # -> promoted

    print("== SMOKE: T2 statik persistence ==")
    _kontrol("observe contract: turuncu promoted action", r_o['action'] == 'promoted')
    _kontrol("observe contract: sari promoted action", r_y['action'] == 'promoted')

    orange_obj = next(b for b in m.confirmed if b.color == 'orange')
    yellow_obj = next(b for b in m.confirmed if b.color == 'yellow')
    _kontrol("turuncu confirmed.statik == True", orange_obj.statik is True)
    _kontrol("sari confirmed.statik == False", yellow_obj.statik is False)
    _kontrol("baslangic: 1 turuncu + 1 sari onayli",
             len(m.get_corridor_buoys()) == 1 and len(m.get_obstacles()) == 1)

    # --- FOV-icinde ama 10s GOZLEMSIZ: her tikte cleanup (gozlem yok) ---
    # Senaryo: bot dururken iki duba da FOV'da fakat YOLO onlari kacirsa
    # (glare/oklüzyon). Dinamik sari LOS-miss biriktirip ~7s'de purge olur;
    # statik turuncu duvar ASLA purge olmaz.
    yellow_purged_at = None
    for t in range(1, 12):           # t=1..11 s
        m.cleanup(float(t), BOT_LAT, BOT_LON, BOT_HEAD)
        if yellow_purged_at is None and len(m.get_obstacles()) == 0:
            yellow_purged_at = t

    _kontrol("10s FOV-ici gozlemsiz: TURUNCU confirmed'de KALIR",
             len(m.get_corridor_buoys()) == 1)
    _kontrol("dinamik SARI phantom (>=2 LOS-miss) PURGE edildi",
             len(m.get_obstacles()) == 0)
    _kontrol(f"sari purge zamanlamasi makul (t={yellow_purged_at}s, ~7s civari)",
             yellow_purged_at is not None and 6 <= yellow_purged_at <= 8)

    # --- Uzun sure (>PURGE_UNSEEN=60s) gozlemsiz: statik turuncu yine KALIR ---
    # count=2 < PURGE_COUNT=3 ve unseen>60 -> statik olmasa silinirdi.
    for t in (65.0, 70.0):
        m.cleanup(t, BOT_LAT, BOT_LON, BOT_HEAD)
    _kontrol("70s gozlemsiz: statik TURUNCU PURGE_UNSEEN'den MUAF (kalir)",
             len(m.get_corridor_buoys()) == 1)

    # --- EVICT: bot 250m uzaklassin -> STATIK turuncu MUAF (kalir), DINAMIK silinir ---
    # T2/defect C: statik duvar EVICT_DISTANCE'tan da MUAF (gecilmis duvar GN4->GN5
    # 141m + pay icinde haritada kalir). Dinamik sari ise 200m+ uzaklasinca silinir.
    far_lat, far_lon = _ileri_gps(BOT_LAT, BOT_LON, 0.0, 250.0)
    # Bot'un eski konumunda (~15m) taze bir dinamik sari ekle+onayla (purge edilmemis)
    m.observe(yellow_lat, yellow_lon, 'yellow', 71.0)
    m.observe(yellow_lat, yellow_lon, 'yellow', 71.1)   # -> promoted (count=2)
    m.cleanup(72.0, far_lat, far_lon, BOT_HEAD)
    _kontrol("EVICT (200m): statik TURUNCU 250m'de de MUAF (kalir)",
             len(m.get_corridor_buoys()) == 1)
    _kontrol("EVICT (200m): dinamik SARI 250m'de silinir (statik degil)",
             len(m.get_obstacles()) == 0)

    print(f"\nget_stats sonrasi: {m.get_stats()}")
    print("\n== SONUC ==", "TUM TESTLER PASS" if gecti else "BAZI TESTLER FAIL")
    sys.exit(0 if gecti else 1)
