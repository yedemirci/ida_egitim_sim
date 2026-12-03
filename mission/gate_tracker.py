"""GateTracker — Turuncu duba ciftlerinden sanal gecis kapilari (KTR §5.2).

KTR §5.2 alintisi:
    "Koridor icindeki ardisik duba ciftleri sanal gecis kapilari olarak
     isaretlenir; arac bu kapilara belirli mesafeden yaklastiginda gecisi
     dogrular ve odagini bir sonraki kapiya cevirir."

Faz 7 yukseltmesi (2026-06-27): sadece sayim modundan AKTIF NAVIGASYON
HEDEF URETICI moduna gecis. BuoyMap'teki onayli turuncu dubalardan otomatik
cift olusturur ve Pure Pursuit'a "bir sonraki kapi" hedefini sunar. P2'de
sari engellerin orta hattindan dalmamayi saglar (kullanici onayli tasarim
karari, KTR §5.2'ye birebir uyum).

Eski yer: gorev1_otonom.py satir 64-93 (Faz 3 oncesi monolit).
"""
import math
import time

from common.geodetic import gps_bearing, gps_distance


class GateTracker:
    """Turuncu duba ciftlerinden sanal kapilar olusturur + aktif hedef
    sunar (KTR §5.2 'odagini bir sonraki kapiya cevirir')."""

    # Cift esleme (BuoyMap'ten otomatik)
    PAIR_FORWARD_TOLERANCE_M = 8.0   # sol-sag forward mesafe farki esigi
    PAIR_LATERAL_MIN_M = 2.5         # cok yakin (ayni duba sayilmasin)
    PAIR_LATERAL_MAX_M = 20.0        # cok uzak (farkli koridor)
    DEDUP_GATE_DIST_M = 6.0          # ayni kapi tekrar eklenmesin

    # Gecis dogrulama
    PASS_TRIGGER_DIST_M = 4.0        # kapiya bu mesafede gec sayilir
    MIN_GATE_INTERVAL_S = 3.0        # ayni anda iki kapi sayilmasin

    # Hedefleme
    ACTIVE_FORWARD_MIN_M = 1.0       # 1m'den yakin olanlar zaten gecildi say
    ACTIVE_FORWARD_MAX_M = 25.0      # cok uzak kapilara odaklanma (gurultu)
    ACTIVE_LATERAL_HALF_RAD = 1.20   # ±69° on koni (bot ileri yonu)

    def __init__(self):
        self.gate_count = 0
        # gates: list of dicts: {'lat', 'lon', 'sol_lat', 'sol_lon',
        #                       'sag_lat', 'sag_lon', 'passed', 'created_t'}
        self.gates = []
        self.min_gate_interval = self.MIN_GATE_INTERVAL_S  # legacy alias
        self.last_gate_time = 0.0

    # ----------------------------------------------------------
    # ESKİ API — geri uyum (sadece sayim kullanan kod kirilmasin)
    # ----------------------------------------------------------

    def add_gate(self, lat1, lon1, lat2, lon2):
        """Manuel kapi ekleme (eski API). Yeni kod update_from_buoy_map()
        kullanmali."""
        mid_lat = (lat1 + lat2) / 2.0
        mid_lon = (lon1 + lon2) / 2.0
        for g in self.gates:
            if gps_distance(g['lat'], g['lon'], mid_lat, mid_lon) < self.DEDUP_GATE_DIST_M:
                return
        self.gates.append({
            'lat': mid_lat, 'lon': mid_lon,
            'sol_lat': lat1, 'sol_lon': lon1,
            'sag_lat': lat2, 'sag_lon': lon2,
            'passed': False, 'created_t': time.time(),
        })

    def check_passage(self, boat_lat, boat_lon):
        """Tekne gecilmemis bir kapiya PASS_TRIGGER_DIST_M'den yakin mi?
        Yakinsa kapi gecildi say ve gate_count++."""
        now = time.time()
        if now - self.last_gate_time < self.min_gate_interval:
            return False
        for g in self.gates:
            if not g['passed']:
                if gps_distance(boat_lat, boat_lon, g['lat'], g['lon']) < self.PASS_TRIGGER_DIST_M:
                    g['passed'] = True
                    self.gate_count += 1
                    self.last_gate_time = now
                    return True
        return False

    # ----------------------------------------------------------
    # FAZ 7 YENİ API — BuoyMap'ten otomatik kapi + aktif hedef
    # ----------------------------------------------------------

    def update_from_buoy_map(self, buoy_map, boat_lat, boat_lon, boat_heading):
        """BuoyMap'ten onayli turuncu dubalari al, bot ileri yonunde sol/sag
        olarak ayrip esle. Yeni kapi bulundukca self.gates'e ekle.

        Args:
            buoy_map: BuoyMap instance (get_corridor_buoys kullanir)
            boat_lat, boat_lon: tekne GPS
            boat_heading: tekne yon (rad, ENU 0=Dogu)
        """
        if boat_heading is None:
            return
        orange = buoy_map.get_corridor_buoys()
        if len(orange) < 2:
            return

        cos_lat = math.cos(math.radians(boat_lat))
        sol_list = []  # (forward_m, lateral_m, buoy)
        sag_list = []

        for b in orange:
            de_m = (b.lon - boat_lon) * 111000.0 * cos_lat
            dn_m = (b.lat - boat_lat) * 111000.0
            # Bot frame transform (forward = heading yonu, sol = +pi/2)
            fwd = de_m * math.cos(boat_heading) + dn_m * math.sin(boat_heading)
            lat_pos = -de_m * math.sin(boat_heading) + dn_m * math.cos(boat_heading)
            if fwd < 0:
                continue  # Bot arkasinda
            if fwd > self.ACTIVE_FORWARD_MAX_M * 1.5:
                continue  # Cok uzak (gurultu)
            if lat_pos > 0:
                sol_list.append((fwd, lat_pos, b))
            else:
                sag_list.append((fwd, lat_pos, b))

        sol_list.sort()  # yakindan uzaga
        sag_list.sort()

        # Her sol icin en yakin (forward mesafe farki en kucuk) sag esle
        for fs, ls, sol_b in sol_list:
            best_sag = None
            best_fd = self.PAIR_FORWARD_TOLERANCE_M + 1.0
            for fr, lr, sag_b in sag_list:
                fd = abs(fs - fr)
                lateral_gap = ls + abs(lr)  # sol pozitif + sag mutlak
                if (fd < self.PAIR_FORWARD_TOLERANCE_M
                        and self.PAIR_LATERAL_MIN_M <= lateral_gap
                        <= self.PAIR_LATERAL_MAX_M
                        and fd < best_fd):
                    best_sag = sag_b
                    best_fd = fd
            if best_sag is not None:
                self.add_gate(sol_b.lat, sol_b.lon, best_sag.lat, best_sag.lon)

    # Faz 7: Şerit bias (kapı orta noktası sarı engelin üstüne oturmasın)
    LANE_BIAS_M = 2.0            # m, kapıyı boş şeride kaydırma miktarı
    LANE_CHECK_RADIUS_M = 4.0    # m, kapı orta noktasına bu kadar yakın sarı varsa bias uygula

    def get_active_target_gate(self, boat_lat, boat_lon, boat_heading,
                               obstacles=None, lane_sign=0):
        """Bir sonraki gecilmemis kapi (bot ileri yonunde, en yakin).

        KTR §5.2: "odagini bir sonraki kapiya cevirir"

        Faz 7 — şerit bias: kapı orta noktası iki turuncu duvarın ortasıdır
        ama P2'de sarı engeller TAM bu orta hatta dizilidir. Orta noktaya yakın
        sarı varsa kapı hedefi boş şeride (lane_sign yönüne) LANE_BIAS_M kaydırılır
        → bot sarının üstüne sürmez, şeritten akar.

        Args:
            obstacles: sarı engel listesi (.lat/.lon) — None ise bias yok
            lane_sign: +1 sol şerit, -1 sağ şerit, 0 bias yok (APF halleder)

        Returns:
            (gate_lat, gate_lon, gate_dist_m) veya None
        """
        if boat_heading is None or not self.gates:
            return None

        candidates = []
        for g in self.gates:
            if g['passed']:
                continue
            bearing = gps_bearing(boat_lat, boat_lon, g['lat'], g['lon'])
            dh = bearing - boat_heading
            while dh > math.pi:
                dh -= 2 * math.pi
            while dh < -math.pi:
                dh += 2 * math.pi
            if abs(dh) > self.ACTIVE_LATERAL_HALF_RAD:
                continue  # Yan/arka kapi - hedefleme
            dist = gps_distance(boat_lat, boat_lon, g['lat'], g['lon'])
            if dist < self.ACTIVE_FORWARD_MIN_M or dist > self.ACTIVE_FORWARD_MAX_M:
                continue
            candidates.append((dist, g))

        if not candidates:
            return None
        candidates.sort()
        d, g = candidates[0]
        gate_lat, gate_lon = g['lat'], g['lon']

        # Şerit bias: orta noktaya yakın sarı engel varsa boş şeride kaydır
        if obstacles and lane_sign != 0:
            blocked = any(
                gps_distance(gate_lat, gate_lon, b.lat, b.lon)
                < self.LANE_CHECK_RADIUS_M
                for b in obstacles)
            if blocked:
                # Perpendiküler yön: sol = heading + pi/2, sağ = heading - pi/2
                perp = boat_heading + (math.pi / 2.0) * lane_sign
                de = self.LANE_BIAS_M * math.cos(perp)
                dn = self.LANE_BIAS_M * math.sin(perp)
                gate_lat = gate_lat + dn / 111319.49
                gate_lon = gate_lon + de / (
                    111319.49 * math.cos(math.radians(gate_lat)))

        return (gate_lat, gate_lon, d)

    def get_stats(self):
        """Diag/log icin: toplam kapi, gecilen, aktif (gecilmemis)."""
        total = len(self.gates)
        passed = sum(1 for g in self.gates if g['passed'])
        return {
            'total': total, 'passed': passed, 'active': total - passed,
            'gate_count': self.gate_count,
        }
