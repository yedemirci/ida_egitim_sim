"""L3 Yerel İz Planlayıcı — P2 Parkur Öngörülü Yörünge Sistemi (KTR §5.2).

YAKLAŞIM
--------
Frenet-frame yanal-sapma profili + raised-cosine engel çıkıntıları +
elastic-band (ip modeli) eğrilik yumuşatma + histerezisli şerit koruma.

Koridor-frame'de centerline'dan yanal sapma profili ``δ(s)`` üretilir,
s ∈ [0, HORİZON]. Sarı engellerin çevresine yumuşak (raised-cosine)
çıkıntı eklenir, geçiş tarafı (şerit) açıklık + histerezis ile seçilir,
eğrilik ``κ_max`` ile sınırlanır, profil her zaman turuncu duvarların
İÇİNE clamp'lenir (koridor containment garanti). Çıktı Pure Pursuit ile
uyumlu referans yol + lookahead noktasıdır.

NEDEN FRENET (VFH+/DWA değil)
-----------------------------
- VFH+ : polar histogram → ayrık yön kuantizasyonu, ön-görülü geçiş tarafı
  seçimi zayıf. P2'nin tekil-sıra sarı geometrisi için kaba kalır.
- DWA  : hız-steer taraması + DP → ağır (10 Hz'de ~ms bütçesi), 7 engel
  için overkill. Dinamik engel yok → tarama gereksiz.
- Frenet + elastic-band : deterministik, şeffaf math, centerline hizalı,
  engel-spesifik çıkıntı, eğrilik-limitli yumuşak hareket, sıkı koridor
  containment. KTR'deki "yumuşak + öngörülü iz" ile birebir.

İŞARET / BİRİM KONVANSİYONU (tüm L2-L6 modüllerinde AYNI)
--------------------------------------------------------
- Açılar rad, ENU: 0 = Doğu, +π/2 = Kuzey (common.geodetic).
- Yanal işaret: + = SOL / port, − = SAĞ / starboard (PurePursuit.cross_track
  ile aynı). ``lateral_bounds → (sol > 0, sag < 0)``. ``δ > 0`` SOLA iter.
- lane_sign: +1 = SOL'dan geç, −1 = SAĞ'dan geç.
- ENU↔GPS: de = (lon2-lon1)·cos(lat)·111000, dn = (lat2-lat1)·111000.

PURE modül: yalnız ``math`` + ``common.geodetic``. ROS/cv2/numpy YOK →
import-safe, smoke-test edilebilir.
"""
import math

# Import-safe: hem `python3 -m mission.yerel_planlayici` hem de
# `python3 mission/yerel_planlayici.py` (repo kökü sys.path'te değilken)
# çalışsın diye savunmalı import.
try:
    from common.geodetic import gps_bearing, gps_distance, normalize_angle
except ImportError:  # pragma: no cover - sadece standalone çalıştırmada
    import os
    import sys
    _KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    if _KOK not in sys.path:
        sys.path.insert(0, _KOK)
    from common.geodetic import gps_bearing, gps_distance, normalize_angle


# ENU yaklaşık ölçek (common.geodetic ile birebir, küre yaklaşımı)
_M_PER_DEG = 111000.0


def _clamp(x, low, high):
    """Skaleri [low, high] aralığına sıkıştır."""
    if low > high:
        low, high = high, low
    return max(low, min(high, x))


class YerelPlanlayici:
    """Frenet-frame yanal-offset yerel iz planlayıcı (L3).

    Tek state: histerezisli şerit kararı (``self._lane_sign``,
    +1 = sol, −1 = sağ, 0 = henüz karar yok). Aksi tüm hesap saf.

    Parametreler
    ------------
    horizont_m         : ileri planlama ufku (m). 15 m engel + 3 m marj.
    adim_m             : centerline örnekleme adımı (m). 1 m → 19 node.
    guvenli_marj_m     : engel/duvar güvenlik marjı (m).
    bot_yari_genislik_m: tekne yarı genişliği (m), clamp marjına eklenir.
    kappa_max          : maksimum eğrilik (rad/m), elastic-band limiti.
    lane_histerezis    : şerit değişimi için gereken ardışık tik sayısı.
    """

    # --- Sabit varsayılanlar (BİRLEŞİK PARAMETRELER) ---
    LOOKAHEAD_M = 12.0          # Pure Pursuit lookahead mesafesi (m)
    GAP_HISTEREZIS_M = 0.5      # şerit seçiminde açıklık farkı eşiği (m)
    ENGEL_YARICAP_M = 0.25      # sarı duba ~0.5 m çap → yarıçap
    # PER-OBSTACLE WEAVING (T1 kök çözümü, KTR §5.2):
    STATION_TRIGGER_M = 8.0     # bu mesafe içinde iki-taraf-infeasible engel →
                                # station_keep (kontrollü dur + pozisyon-hold sinyali)
    W_BASELINE = 0.6            # (LEGACY — eski partition-of-unity taban ağırlığı;
                                # tek-taraflı bariyer tasarımında KULLANILMIYOR,
                                # geriye-uyum için tutuldu. Bkz. plan_path §3b-4)
    _RELAX_ITER = 80            # elastic-band relaxation iterasyon üst sınırı
    _RELAX_BETA = 0.5           # relaxation adım katsayısı
    # Mesafe-ölçekli raised-cosine bump genişliği (eski partition-of-unity için;
    # bump_genislik() public API geriye-uyumu korunur). Çekirdek plan artık
    # _zarf_genislik (eğrilik-eşlenik tek-taraflı bariyer) kullanır.
    _BUMP_KATSAYI = 2.0         # bump ~ engel mesafesinin 2 katı (tabandan tepeye)
    _BUMP_MIN_M = 8.0           # yakın engel için minimum bump genişliği (m)
    # TEK-TARAFLI BARİYER ZARFI (T1 v2 kök çözümü). Eğrilik-eşlenik genişlik:
    # derin gate (centerline) GENİŞ zarf → yumuşak derin sapma; sığ gate (kenar)
    # DAR zarf → komşu engele taşma az. half = π·√(|g|/(2κ)); şu aralıkta sınırlı:
    _ZARF_WMIN_M = 8.0          # minimum zarf genişliği (m)
    _ZARF_WMAX_M = 24.0         # maksimum zarf genişliği (m)
    # CLEARANCE GÜVENLİK AĞI (R5 mutlak): sıralı-engel sıkışmasında (zıt-taraf
    # bariyer çakışması, <5 m aralık) bir engelin gerçekleşen açıklığı bu hard
    # floor'un altına düşerse station_keep tetiklenir (çarpma değil dur+repoz).
    _CLEARANCE_HARD_FLOOR_M = 1.5
    # PER-OBSTACLE histerezis state grace (defect B): engel ardışık bu kadar
    # tikten FAZLA ufuk-dışı/FOV-dışı kalırsa state temizlenir; daha kısa geçici
    # kayıplarda (FOV titremesi, P2 dönüş) commit edilmiş taraf KORUNUR (jitter yok).
    LANE_STATE_GRACE_TICK = 8

    def __init__(self, horizont_m=18.0, adim_m=1.0, guvenli_marj_m=3.0,
                 bot_yari_genislik_m=0.3, kappa_max=0.22, lane_histerezis=5,
                 nominal_yari_genislik_m=8.5):
        self.horizont_m = float(horizont_m)
        self.adim_m = float(adim_m)
        self.guvenli_marj_m = float(guvenli_marj_m)
        self.bot_yari_genislik_m = float(bot_yari_genislik_m)
        # κ_max: maksimum eğrilik (rad/m). 0.22 → min dönüş yarıçapı ~4.5 m
        # (küçük İDA için yumuşak ama 3 m yanal kaçışı koruyabilecek kadar
        # serbest; eski 0.15 değeri uzaktaki engel açıklığını öldürüyordu).
        self.kappa_max = float(kappa_max)
        self.lane_histerezis = int(lane_histerezis)
        # Koridor query'leri patlarsa kullanılacak nominal yarı genişlik
        # (KoridorModeli ile aynı varsayılan 8.5 m). Hardcoded 8.5 yerine.
        self.nominal_half_m = float(nominal_yari_genislik_m)
        # Mesafe-ölçekli bump üst sınırı: ufkun 2 katı (uzak engel tüm ufka yayılır)
        self._BUMP_MAX_M = 2.0 * self.horizont_m

        # Duvardan toplam içeri çekilme: marj + tekne yarı genişliği
        self.clamp_marj_m = self.guvenli_marj_m + self.bot_yari_genislik_m

        # Histerezisli şerit state'i (GLOBAL — geriye-uyum / en yakın engel lane_sign)
        self._lane_sign = 0           # +1 sol, −1 sağ, 0 karar yok
        self._lane_aday = 0           # bekleyen aday şerit
        self._lane_aday_sayac = 0     # adayın ardışık tik sayısı

        # PER-OBSTACLE histerezis state'i (buoy.id -> ...). Her engel KENDİ
        # fizibilitesine göre geçiş tarafını taşır → tek-global lane_sign'ın
        # alternatif/centerline engelde yarattığı "karar verememe" (T1) çözülür.
        # Haritada olmayan id'ler her tik temizlenir (bellek sızıntısı yok).
        self._lane_signs = {}         # buoy.id -> +1/−1 commit edilmiş taraf
        self._lane_aday_dict = {}     # buoy.id -> bekleyen aday taraf
        self._lane_aday_sayac_dict = {}  # buoy.id -> adayın ardışık tik sayısı
        self._lane_kayip_sayac = {}   # buoy.id -> ardışık ufuk-dışı tik (grace, defect B)

        # Debug / son plan
        self.son_plan = None

    # =====================================================================
    # ANA API
    # =====================================================================
    def plan_path(self, koridor, engeller, bot_lat, bot_lon, bot_heading,
                  boat_forward_m=0.0):
        """Öngörülü yerel iz üret.

        Args:
            koridor       : KoridorModeli (L2). centerline_point / lateral_bounds
                            / corridor_heading / (opsiyonel) is_valid sağlar.
            engeller      : list[Buoy] — BuoyMap.get_obstacles() (sarı).
                            .lat / .lon / .color alanları okunur.
            bot_lat,bot_lon,bot_heading : tekne konumu + yaw (rad ENU).
            boat_forward_m: teknenin centerline üzerindeki ileri projeksiyonu
                            (GN4'ten m). Ufuk bu noktadan ileri örneklenir.

        Returns (dict):
            ref_path          : list[(lat,lon)] (>=2, s=0..H boyunca)
            lookahead         : (lat,lon) Pure Pursuit hedefi
            lookahead_idx     : ref_path içinde lookahead indeksi
            lane_sign         : int (+1 sol, −1 sağ)
            engel_yok         : bool
            valid             : bool (False → p2_kontrol L1/GPS fallback'e düşer)
            warnings          : str (boş ya da ';' ile ayrık uyarılar)
            obstacles_planned : list[Buoy] — ufuk içindeki planlanan engeller
            profile_deltas    : list[float] — yanal sapma profili δ(s) (m)
        """
        uyarilar = []

        # --- 0) Koridor geçerlilik ---
        # Koridor güvenilmez (yetersiz turuncu duvar) ise containment garanti
        # edilemez → ayrıntılı engel planlaması YAPMA, hemen dejenere (düz ileri)
        # plana düş. valid=False ile p2_kontrol L4 fallback'i GN5 GPS çizgisini
        # takip eder; yakın engelleri GuvenlikAmiri Tier1/2 reaktif yakalar.
        valid = self._koridor_gecerli(koridor)
        if not valid:
            return self._dejenere_plan(bot_lat, bot_lon, bot_heading,
                                       uyarilar + ['koridor_gecersiz'])

        # --- 1) Centerline node'larını örnekle ---
        nodes = self._centerline_node_lari(koridor, boat_forward_m, bot_lat,
                                            bot_lon, bot_heading)
        n = len(nodes)
        if n < 2:
            # Hiç node yok → dejenere; düz ileri kısa iz (fail-safe)
            return self._dejenere_plan(bot_lat, bot_lon, bot_heading,
                                       uyarilar + ['node_yok'])

        # --- 2) Ufuk içindeki engelleri koridor-frame'e düşür ---
        engeller_ufukta = self._engelleri_dusur(engeller, koridor, nodes,
                                                 boat_forward_m)
        engel_yok = len(engeller_ufukta) == 0

        # --- 3) PER-OBSTACLE şerit kararı (Frenet gate weaving) ---
        # Her sarı engel için AYRI geçiş tarafı (sign_i) + fizibilite. Tek-global
        # lane_sign (eski _serit_sec) alternatif/centerline engelde "karar
        # verememe → üstüne sürme" üretiyordu (T1). station_keep: yakın bir
        # engel iki taraftan da fizibil değilse True (kontrollü dur sinyali).
        signs, station_keep, feasible = self._serit_sec_per_engel(
            engeller_ufukta, koridor, boat_forward_m)

        # Geriye-uyum lane_sign: en yakın engelin (engeller_ufukta[0]) sign_i'si.
        # _serit_sec() KALDIRILMADI (geriye-uyum/log + _decide_lane alias) ama
        # artık çekirdek planı per-obstacle signs sürüyor.
        if engel_yok:
            lane_sign = self._lane_sign if self._lane_sign != 0 else 1
        else:
            en_yakin_key = self._buoy_key(engeller_ufukta[0]['obs'])
            lane_sign = signs.get(en_yakin_key, 0)
            if lane_sign == 0:
                lane_sign = self._lane_sign if self._lane_sign != 0 else 1
            else:
                self._lane_sign = lane_sign  # legacy global'i senkron tut

        # --- 3b) Tek-taraflı engel BARİYERLERİ (amplitude raised-cosine zarf) ---
        # T1 KÖK ÇÖZÜM (v2): gate g_i ARTIK İKİ-TARAFLI ATTRAKTÖR DEĞİL → TEK-
        # TARAFLI BARİYER. Eski partition-of-unity g_i'yi hedef olarak kullanıp
        # ortalıyordu → (a) W_BASELINE seyreltmesi tek centerline engelde açıklığı
        # 3.55→2.2 m düşürüyor; (b) kenar engelinin sığ gate'i path'i KENDİNE
        # çekip hemen sonraki centerline engele keskin/geç sapma → açıklık 1.05 m
        # (çarpma riski, kullanıcı madde 2/4). Yerine: her engel KENDİ güvenli
        # tarafına bir tek-taraflı zarf dayatır:
        #     sag-pass (sign−1): δ ≤ g_i·shape(s)
        #     sol-pass (sign+1): δ ≥ g_i·shape(s)
        # shape engel tepesinde 1, kenarda 0 (amplitude zarf → 0-geçişi YUMUŞAK
        # eğimli, köşesiz). Zarf İKİ engeli birbirine GÖTÜRMEZ (her biri yalnız
        # güvensiz tarafı keser, path'i çekmez) → kenar-slalom REGRESYONSUZ +
        # centerline/sıralı engel KARARLI geçilir.
        r = self.ENGEL_YARICAP_M + self.bot_yari_genislik_m
        marj = self.guvenli_marj_m
        # Duvar sınırları (containment tabanı) — bariyerler bunların İÇİNDE kalır.
        obs_ust = [nd['sol_offset'] - self.clamp_marj_m for nd in nodes]  # δ üst (sol+)
        obs_alt = [nd['sag_offset'] + self.clamp_marj_m for nd in nodes]  # δ alt (sag−)
        engel_gate = []   # [(s_obs, d_obs, g_i, sign_i)] clearance güvenlik-ağı için
        for eng in engeller_ufukta:
            sign_i = signs.get(self._buoy_key(eng['obs']), 0)
            if sign_i == 0:
                continue  # infeasible engel → bariyer yok (station_keep devralır)
            s_obs = eng['s']
            d_obs = eng['d']  # işaretli yanal (+sol)
            try:
                sol_off, sag_off = koridor.lateral_bounds(boat_forward_m + s_obs)
            except Exception:
                sol_off, sag_off = self.nominal_half_m, -self.nominal_half_m
            g_i = d_obs + sign_i * (r + marj)
            # Duvar içine clamp (containment garanti, koridor dışı bariyer yok)
            g_i = _clamp(g_i, sag_off + self.clamp_marj_m,
                         sol_off - self.clamp_marj_m)
            engel_gate.append((s_obs, d_obs, g_i, sign_i))
            w = self._zarf_genislik(g_i, s_obs)
            for i, nd in enumerate(nodes):
                shape = self._raised_cosine_bump(nd['s'], s_obs, 1.0, w)
                if shape <= 0.0:
                    continue
                bar = g_i * shape
                if sign_i < 0:                      # sag-pass: δ ≤ bar (üst sınır)
                    if bar < obs_ust[i]:
                        obs_ust[i] = bar
                else:                               # sol-pass: δ ≥ bar (alt sınır)
                    if bar > obs_alt[i]:
                        obs_alt[i] = bar

        # --- 4) δ(s): centerline taban (0) + tek-taraflı bariyer projeksiyonu ---
        # Engel yokken δ=0 (centerline'a yapışık); bariyer YALNIZ güvensiz tarafı
        # keser. Çakışan bariyer (lo>hi → iki engel zıt taraftan sıkıştırıyor,
        # <5 m aralık) → güvenli üst sınıra çek; clearance güvenlik-ağı (6b) bu
        # sıkışmayı station_keep ile yakalar (R4/R5).
        delta = [0.0] * n
        for i in range(n):
            lo, hi = obs_alt[i], obs_ust[i]
            delta[i] = hi if lo > hi else _clamp(0.0, lo, hi)

        # --- 5+6) Elastic-band eğrilik yumuşatma (κ≤κ_max) + bariyer/duvar proj ---
        # Bariyerler HARD-FLOOR (clearance garantisi, R5); smoother yalnız bariyer
        # ZARFI İÇİNDE eğriliği düşürür — bariyeri delip engele giremez. Sığ/uzak
        # engelde κ≤κ_max; çok yakın (s<7 m) veya derin sapmada κ fiziksel sınıra
        # (yumuşak USV dönüşü ~R 2 m) çıkar — clearance önceliklidir (R5 > konfor).
        delta = self._smooth_curvature(delta, self.kappa_max, nodes,
                                       obs_alt=obs_alt, obs_ust=obs_ust)

        # --- 6b) CLEARANCE GÜVENLİK AĞI (R5 mutlak) ---
        # Sıralı-engel sıkışmasında (zıt-taraf bariyer çakışması) bir engelin
        # GERÇEKLEŞEN açıklığı hard-floor altına düşerse → station_keep (kontrollü
        # dur + repoz). Tek engel iki-taraf-infeasible kontrolünü (_serit_sec)
        # tamamlar: kombinasyon (sıralı) infeasibility'yi de yakalar.
        if not station_keep:
            for (s_obs, d_obs, g_i, sign_i) in engel_gate:
                # Commit ufku (LOOKAHEAD_M): teknenin yeniden planlamadan önce
                # ilerleyeceği bölge. Bunun içinde clearance hard-floor altındaysa
                # gap'e GİRMEDEN dur (R4/R5); ötesi sonraki tiklerde değerlendirilir.
                if s_obs > self.LOOKAHEAD_M:
                    continue
                if self._gerceklesen_clearance(nodes, delta, s_obs, d_obs) \
                        < self._CLEARANCE_HARD_FLOOR_M:
                    station_keep = True
                    break

        # --- 7) Referans yolu (lat/lon) kur: centerline + δ·normal ---
        ref_path = []
        for i, nd in enumerate(nodes):
            ref_path.append(self._koridor_to_dunya(nd, delta[i]))

        # --- 8) Pure Pursuit lookahead noktası ---
        lookahead_idx = min(n - 1, int(round(self.LOOKAHEAD_M / self.adim_m)))
        lookahead = ref_path[lookahead_idx]

        if engel_yok:
            uyarilar.append('engel_yok')
        # Dar koridor uyarısı
        for nd in nodes:
            if (nd['sol_offset'] - self.clamp_marj_m) <= \
               (nd['sag_offset'] + self.clamp_marj_m):
                uyarilar.append('koridor_dar')
                break

        if station_keep:
            uyarilar.append('station_keep')

        sonuc = {
            'ref_path': ref_path,
            'lookahead': lookahead,
            'lookahead_idx': lookahead_idx,
            'lane_sign': lane_sign,
            'engel_yok': engel_yok,
            'valid': valid,
            'warnings': ';'.join(sorted(set(uyarilar))),
            'obstacles_planned': [e['obs'] for e in engeller_ufukta],
            'profile_deltas': delta,
            # PER-OBSTACLE weaving çıktıları (T1/T4):
            'station_keep': station_keep,           # True → kontrollü dur + pozisyon-hold
            'feasible_signs': feasible,             # [(buoy_id, sign_i, room_sol, room_sag)]
        }
        self.son_plan = sonuc
        return sonuc

    # plan() = plan_path() takma adı (eski tasarım uyumu)
    def plan(self, koridor, engeller, bot_lat, bot_lon, bot_heading,
             boat_forward_m=0.0, **_kw):
        return self.plan_path(koridor, engeller, bot_lat, bot_lon,
                              bot_heading, boat_forward_m)

    def _bump_genislik(self, s_obs):
        """Mesafe-ölçekli raised-cosine çıkıntı s-genişliği (m).

        Geniş bump → ham eğrilik düşük → elastic-band yumuşatma sonrası açıklık
        korunur. UZAK engel (s_obs büyük) için bump'ı ufka yayarak teknenin
        açıklığa kademeli/yumuşak girmesini sağla; YAKIN engel için min taban.

            width = clamp(_BUMP_KATSAYI · s_obs, _BUMP_MIN_M, _BUMP_MAX_M)

        s_obs=15 → width=30 m (κ≈0.07 rad/m, elastic-band'in altında → tepe
        tam korunur, açıklık ≥3 m). Eski sabit 6 m bump κ≈1.8 rad/m spike
        üretip relaxation'da düzleşiyor → açıklık 1.28 m (FAIL) idi.
        """
        w = self._BUMP_KATSAYI * max(float(s_obs), 0.0)
        return _clamp(w, self._BUMP_MIN_M, self._BUMP_MAX_M)

    def bump_genislik(self, s_obs=None):
        """Geriye dönük uyumlu sarmalayıcı (eski API). s_obs verilirse
        mesafe-ölçekli genişlik; verilmezse min taban genişlik."""
        if s_obs is None:
            return self._BUMP_MIN_M
        return self._bump_genislik(s_obs)

    def _zarf_genislik(self, g_i, s_obs):
        """Eğrilik-eşlenik tek-taraflı bariyer zarfı genişliği (m).

        Raised-cosine zarfın TEPE eğriliği |g_i|·½·(π/half)² ≈ κ_max olacak şekilde
        yarı-genişlik seçilir → derin gate (centerline, |g| büyük) GENİŞ zarf
        (yumuşak derin sapma); sığ gate (kenar) DAR zarf (komşu engele taşma az,
        sıralı engelde çakışmayı azaltır). half = π·√(|g_i|/(2·κ_max)); zarfın
        kovandan fazla geriye taşmaması için half ≤ s_obs·0.95; [_ZARF_WMIN,
        _ZARF_WMAX] ile sınırlı. Çok yakın engelde (half kısalır) tepe eğriliği
        κ_max'ı aşar — fiziksel kaçınılmaz, clearance önceliklidir (R5).
        """
        g_abs = abs(g_i)
        kap = max(self.kappa_max, 1e-3)
        if g_abs < 1e-6:
            return self._ZARF_WMIN_M
        half = math.pi * math.sqrt(g_abs / (2.0 * kap))
        half = min(half, max(s_obs * 0.95, 2.0))
        return _clamp(2.0 * half, self._ZARF_WMIN_M, self._ZARF_WMAX_M)

    @staticmethod
    def _gerceklesen_clearance(nodes, delta, s_obs, d_obs):
        """Planlanan profilin bir engele GERÇEKLEŞEN en yakın 2B mesafesi (m).

        Koridor-frame'de engel (s_obs ileri, d_obs yanal); path node'ları
        (nd['s'], delta[i]). Clearance güvenlik-ağı (R5) için kullanılır.
        """
        best = float('inf')
        for i, nd in enumerate(nodes):
            ds = nd['s'] - s_obs
            if abs(ds) > 12.0:
                continue
            dd = delta[i] - d_obs
            d2 = ds * ds + dd * dd
            if d2 < best:
                best = d2
        return math.sqrt(best) if best < float('inf') else float('inf')

    # =====================================================================
    # YARDIMCI: centerline örnekleme + koordinat dönüşümü
    # =====================================================================
    def _centerline_node_lari(self, koridor, boat_forward_m, bot_lat, bot_lon,
                              bot_heading):
        """Ufuk boyunca centerline node'ları örnekle.

        Her node: forward_m (s, tekneye göre 0..H), lat/lon, sol/sag offset,
        normal_vec (ENU sol-birim), heading.
        """
        nodes = []
        s = 0.0
        # Koridor query'leri patlarsa GPS-line fallback için bot referansı
        while s <= self.horizont_m + 1e-6:
            f = boat_forward_m + s
            try:
                lat, lon = koridor.centerline_point(f)
                sol_off, sag_off = koridor.lateral_bounds(f)
                head = koridor.corridor_heading(f)
            except Exception:
                # Koridor query başarısız → düz ileri (bot heading), nominal
                # (hardcoded 8.5 yerine __init__ nominal yarı genişliği).
                lat, lon = self._bot_ileri(bot_lat, bot_lon, bot_heading, s)
                sol_off, sag_off = self.nominal_half_m, -self.nominal_half_m
                head = bot_heading
            # Normal (sol-birim) ENU: (-sin h, cos h) = (east, north)
            norm_e = -math.sin(head)
            norm_n = math.cos(head)
            nodes.append({
                's': s,
                'lat': lat,
                'lon': lon,
                'sol_offset': sol_off,
                'sag_offset': sag_off,
                'norm_e': norm_e,
                'norm_n': norm_n,
                'heading': head,
            })
            s += self.adim_m
        return nodes

    @staticmethod
    def _bot_ileri(bot_lat, bot_lon, bot_heading, ileri_m):
        """Tekneden heading yönünde ileri_m metre ötedeki GPS (fallback)."""
        cos_lat = math.cos(math.radians(bot_lat))
        de = math.cos(bot_heading) * ileri_m
        dn = math.sin(bot_heading) * ileri_m
        return (bot_lat + dn / _M_PER_DEG,
                bot_lon + de / (cos_lat * _M_PER_DEG))

    @staticmethod
    def _koridor_to_dunya(node, delta):
        """Centerline node + yanal sapma δ → GPS (lat, lon).

        delta > 0 → SOL (port). normal = sol-birim ENU.
        """
        cos_lat = math.cos(math.radians(node['lat']))
        d_n = delta * node['norm_n']           # kuzey ofset (m)
        d_e = delta * node['norm_e']           # doğu ofset (m)
        lat = node['lat'] + d_n / _M_PER_DEG
        lon = node['lon'] + d_e / (cos_lat * _M_PER_DEG)
        return (lat, lon)

    # =====================================================================
    # YARDIMCI: engel projeksiyonu (dünya → koridor-frame)
    # =====================================================================
    def _engelleri_dusur(self, engeller, koridor, nodes, boat_forward_m):
        """Sarı engelleri koridor-frame (s_obs tekneye göre, lat_obs işaretli)
        koordinatına düşür; sadece [0, H] ufkunda olanları döndür."""
        sonuc = []
        if not engeller:
            return sonuc
        for obs in engeller:
            renk = getattr(obs, 'color', 'yellow')
            if renk != 'yellow':
                continue
            o_lat = getattr(obs, 'lat', None)
            o_lon = getattr(obs, 'lon', None)
            if o_lat is None or o_lon is None:
                continue
            s_obs, lat_obs = self._dunya_to_koridor(o_lat, o_lon, nodes)
            if s_obs is None:
                continue
            # SADECE önde/mevcut konumdaki engelleri planla (s >= 0). Eskiden
            # -0.5 tampon vardı → teknenin az gerisindeki (s=-0.3) engel hâlâ
            # planlanıp uzaysal olarak imkânsız agresif sapma üretiyordu
            # ("ani dönüş yok" gereksinimini ihlal). Arkadaki engel geçmiştir.
            if 0.0 <= s_obs <= self.horizont_m:
                sonuc.append({'obs': obs, 's': s_obs, 'd': lat_obs})
        # Tekneye yakından uzağa sırala
        sonuc.sort(key=lambda e: e['s'])
        return sonuc

    @staticmethod
    def _dunya_to_koridor(lat, lon, nodes):
        """Brute-force: en yakın centerline node'una projeksiyon.

        Döner: (s_obs, lat_obs)  — s tekneye göre ileri (m, İŞARETLİ), lat
        işaretli (+sol).

        s_obs en yakın node'un arc-length'ine, o node'un teğeti boyunca İŞARETLİ
        ileri kalıntı eklenerek bulunur. Böylece teknenin GERİSİNDEKİ engel
        (en yakın node = node[0], s=0, fakat teğet boyunca negatif kalıntı)
        s_obs < 0 verir → `_engelleri_dusur` içindeki `0.0 <= s_obs` filtresi
        onu DOĞRU biçimde eler (defect 7: arkadaki engel geleceği planlamaz).
        """
        best_d = float('inf')
        best = None
        for nd in nodes:
            d = gps_distance(lat, lon, nd['lat'], nd['lon'])
            if d < best_d:
                best_d = d
                best = nd
        if best is None:
            return None, None
        # (engel − node) ENU ofseti
        cos_lat = math.cos(math.radians(best['lat']))
        de = (lon - best['lon']) * cos_lat * _M_PER_DEG
        dn = (lat - best['lat']) * _M_PER_DEG
        # İşaretli yanal mesafe: ofset · sol-birim normal (ENU)
        lat_obs = de * best['norm_e'] + dn * best['norm_n']
        # İşaretli ileri kalıntı: ofset · teğet-birim (node heading). En yakın
        # node tam ayak olmayabilir → arc-length'i bu kalıntı ile düzelt.
        fwd_kalinti = de * math.cos(best['heading']) + dn * math.sin(best['heading'])
        s_obs = best['s'] + fwd_kalinti
        return s_obs, lat_obs

    # =====================================================================
    # ŞERİT SEÇİMİ (histerezis, zigzag önleme)
    # =====================================================================
    def _serit_sec(self, engeller_ufukta, koridor, boat_forward_m):
        """Geçiş tarafını seç: en yakın engelin iki yanındaki açıklığı
        karşılaştır, geniş tarafı seç; histerezis ile zigzag önle.

        Döner: +1 (SOL'dan geç) | −1 (SAĞ'dan geç).
        """
        if not engeller_ufukta:
            # Engel yok → mevcut şeridi koru (yoksa nötr → sol varsay)
            return self._lane_sign if self._lane_sign != 0 else 1

        ilk = engeller_ufukta[0]
        s_obs = ilk['s']
        lat_obs = ilk['d']
        try:
            sol_off, sag_off = koridor.lateral_bounds(boat_forward_m + s_obs)
        except Exception:
            # Hardcoded 8.5 yerine __init__ nominal yarı genişliği (KoridorModeli
            # ile aynı varsayılan) → tek kaynaktan tutarlı.
            sol_off, sag_off = self.nominal_half_m, -self.nominal_half_m

        r = self.ENGEL_YARICAP_M + self.bot_yari_genislik_m
        # SOL'dan geçiş açıklığı: sol duvar (+) ile engel sol kenarı arası
        gap_sol = sol_off - (lat_obs + r)
        # SAĞ'dan geçiş açıklığı: engel sağ kenarı ile sağ duvar (−) arası
        gap_sag = (lat_obs - r) - sag_off

        if gap_sol > gap_sag + self.GAP_HISTEREZIS_M:
            tercih = +1   # sol — belirgin biçimde daha açık
        elif gap_sag > gap_sol + self.GAP_HISTEREZIS_M:
            tercih = -1   # sağ — belirgin biçimde daha açık
        elif self._lane_sign != 0:
            # Denk açıklık (histerezis eşiği içinde) → mevcut şeridi KORU
            # (zigzag yok, smooth gereksinimi).
            tercih = self._lane_sign
        else:
            # İLK karar + denk açıklık (örn. tam merkez engel): rastgele/sabit
            # +1 yerine DETERMİNİSTİK geometri-temelli seçim. Önce histerezis
            # eşiğinin ALTINDA da olsa ham açıklık farkına bak; tam eşitse
            # engelin yanal işaretinin TERSİ tarafı seç (engel solda → sağ daha
            # açık → sağdan geç); tam merkez & tam denk ise varsayılan sol.
            if gap_sag > gap_sol:
                tercih = -1
            elif gap_sol > gap_sag:
                tercih = +1
            elif lat_obs > 1e-3:
                tercih = -1   # engel solda → sağdan geç
            elif lat_obs < -1e-3:
                tercih = +1   # engel sağda → soldan geç
            else:
                tercih = +1   # tam merkez & tam denk → determinist varsayılan sol

        return self._histerezis_uygula(tercih)

    # _decide_lane API takma adı
    def _decide_lane(self, obstacles_in_horizon, koridor_modeli,
                     current_lane_sign, bot_lat, bot_lon, bot_heading):
        if current_lane_sign is not None:
            self._lane_sign = current_lane_sign
        return self._serit_sec(obstacles_in_horizon, koridor_modeli, 0.0)

    def _histerezis_uygula(self, tercih):
        """Şerit kararına histerezis uygula. Mevcut şeritten farklı tercih,
        en az ``lane_histerezis`` ardışık tik onaylanana dek commit edilmez."""
        if self._lane_sign == 0:
            # İlk karar → hemen commit
            self._lane_sign = tercih
            self._lane_aday = 0
            self._lane_aday_sayac = 0
            return self._lane_sign

        if tercih == self._lane_sign:
            # Mevcut şerit doğrulandı → aday sıfırla
            self._lane_aday = 0
            self._lane_aday_sayac = 0
            return self._lane_sign

        # Farklı şerit isteniyor → aday sayacını ilerlet
        if tercih == self._lane_aday:
            self._lane_aday_sayac += 1
        else:
            self._lane_aday = tercih
            self._lane_aday_sayac = 1

        if self._lane_aday_sayac >= self.lane_histerezis:
            # Yeterli süre dayandı → şerit değiştir
            self._lane_sign = self._lane_aday
            self._lane_aday = 0
            self._lane_aday_sayac = 0

        return self._lane_sign

    # =====================================================================
    # PER-OBSTACLE ŞERİT SEÇİMİ (Frenet gate weaving — T1 kök çözümü)
    # =====================================================================
    @staticmethod
    def _buoy_key(buoy):
        """Engel için histerezis sözlüğü anahtarı. Buoy.id varsa onu kullan
        (kalıcı kimlik); yoksa (smoke-test duck-type) yuvarlanmış GPS'ten
        kararlı anahtar üret."""
        bid = getattr(buoy, 'id', None)
        if bid is not None:
            return bid
        return ('xy', round(getattr(buoy, 'lat', 0.0), 7),
                round(getattr(buoy, 'lon', 0.0), 7))

    def _serit_sec_per_engel(self, engeller_ufukta, koridor, boat_forward_m):
        """HER ENGEL İÇİN AYRI geçiş tarafı seç (per-obstacle weaving).

        Tek-global lane_sign yerine her sarı engele KENDİ fizibilitesine göre
        sol(+1) / sağ(−1) / infeasible(0) tarafı atanır. Bu, centerline ve
        alternatif (sağ-sol-sağ) engellerde "karar verememe → düz gidip üstüne
        sürme" hatasının (T1) matematiksel kök çözümüdür: tek lane TÜM engelleri
        avlayamaz; lane=+1 iken SOLDAKİ engele doğru sapıp çarpıyordu.

        Her engel i için (s_i ileri, d_i işaretli +sol):
            room_sol = sol_off − (d_i + r) − marj   # SOL/port'tan geçiş açıklığı
            room_sag = (d_i − r) − sag_off − marj    # SAĞ/starboard'tan açıklık
        Açıklığı fazla taraf seçilir; iki taraf da denk ise DETERMİNİSTİK
        tie-break (jitter yok); iki taraf da <0 ise infeasible (0) → yakınsa
        station_keep.

        Döner:
            signs        : dict[buoy_key -> int]  (+1 sol, −1 sağ, 0 infeasible)
            station_keep : bool  (STATION_TRIGGER_M içinde infeasible engel var)
            feasible     : list[(buoy_id, sign_i, room_sol, room_sag)]
        """
        signs = {}
        feasible = []
        station_keep = False

        # GRACE'li state temizliği (defect B): commit edilmiş geçiş tarafı bir
        # GEÇİCİ ufuk-dışı/FOV kaybında DÜŞÜRÜLMEZ → yeniden görünen engelde
        # zigzag/jitter yok. Engel ardışık LANE_STATE_GRACE_TICK'ten FAZLA kayıpsa
        # (kalıcı kayıp) tüm state'i temizle (bellek sızıntısı yok).
        aktif = {self._buoy_key(eng['obs']) for eng in engeller_ufukta}
        tum_keys = (set(self._lane_signs) | set(self._lane_aday_dict)
                    | set(self._lane_aday_sayac_dict) | set(self._lane_kayip_sayac))
        for k in tum_keys:
            if k in aktif:
                self._lane_kayip_sayac[k] = 0
            else:
                kayip = self._lane_kayip_sayac.get(k, 0) + 1
                if kayip > self.LANE_STATE_GRACE_TICK:
                    for d in (self._lane_signs, self._lane_aday_dict,
                              self._lane_aday_sayac_dict, self._lane_kayip_sayac):
                        d.pop(k, None)
                else:
                    self._lane_kayip_sayac[k] = kayip

        r = self.ENGEL_YARICAP_M + self.bot_yari_genislik_m
        marj = self.guvenli_marj_m

        for eng in engeller_ufukta:
            buoy = eng['obs']
            key = self._buoy_key(buoy)
            s_i = eng['s']
            d_i = eng['d']  # işaretli yanal (+sol)
            try:
                sol_off, sag_off = koridor.lateral_bounds(boat_forward_m + s_i)
            except Exception:
                sol_off, sag_off = self.nominal_half_m, -self.nominal_half_m

            room_sol = sol_off - (d_i + r) - marj
            room_sag = (d_i - r) - sag_off - marj

            if room_sol > 0.0 and room_sag > 0.0:
                # İki taraf da fizibil → geniş tarafı seç (histerezis eşikli)
                if room_sol > room_sag + self.GAP_HISTEREZIS_M:
                    tercih = +1
                elif room_sag > room_sol + self.GAP_HISTEREZIS_M:
                    tercih = -1
                else:
                    # Denk açıklık → commit edilmiş tarafı KORU; yoksa
                    # determinist tie-break (room_sag ≳ room_sol → sağ). Defect E:
                    # 1e-8 epsilon → float yuvarlamasında (room_sag≈room_sol)
                    # kararlı, stres'te jitter yok.
                    tercih = self._lane_signs.get(key, 0) or (
                        -1 if room_sag >= room_sol - 1e-8 else +1)
            elif room_sol > 0.0:
                tercih = +1                      # yalnız SOL fizibil
            elif room_sag > 0.0:
                tercih = -1                      # yalnız SAĞ fizibil
            else:
                tercih = 0                       # iki taraf da infeasible
                # Defect D: <= (off-by-one). s_i == STATION_TRIGGER_M sınırında da
                # (dar koridor + geniş marj + centerline engel) station_keep şart.
                if s_i <= self.STATION_TRIGGER_M:
                    station_keep = True

            if tercih == 0:
                # Infeasible → histerezis YOK (commit edilmiş sign korunur,
                # fizibilite dönerse devam eder). Kapı hesaplanmaz.
                sign_i = 0
            else:
                sign_i = self._histerezis_uygula_engel(key, tercih)

            signs[key] = sign_i
            feasible.append((getattr(buoy, 'id', key), sign_i,
                             room_sol, room_sag))

        # === F5 YAN-YANA ZIT-COMMIT ORTAK-TARAF ÇÖZÜCÜ (opsiyonel bayrak) ===
        # Per-engel taraf seçimi komşuyu bilmiyordu: |Δs|<6m iki engel ZIT
        # taraflara commit edilirse tekne ikisinin ARASINDAN geçmeye zorlanır;
        # aradaki boşluk < 2·(r+marj) ise fiziksel sığmaz → bariyer çakışması/
        # deadlock. Çözüm: dar-aralıklı zıt çifti KÜME olarak ele al, kümenin
        # geniş tarafından ORTAK geçiş ata. Varsayılan KAPALI (attr yok/False →
        # davranış birebir eski) — gorev1 p2_f5_gate bayrağıyla açılır.
        if getattr(self, 'ortak_taraf_cozucu', False) and len(engeller_ufukta) >= 2:
            es = list(engeller_ufukta)
            for i in range(len(es)):
                for j in range(i + 1, len(es)):
                    ki_ = self._buoy_key(es[i]['obs'])
                    kj_ = self._buoy_key(es[j]['obs'])
                    si, sj = signs.get(ki_, 0), signs.get(kj_, 0)
                    if si == 0 or sj == 0 or si == sj:
                        continue
                    if abs(es[i]['s'] - es[j]['s']) > 6.0:
                        continue
                    d_lo = min(es[i]['d'], es[j]['d'])
                    d_hi = max(es[i]['d'], es[j]['d'])
                    if (d_hi - d_lo) >= 2.0 * (r + marj):
                        continue          # arada gerçek geçit var → zıt taraf meşru
                    s_orta = 0.5 * (es[i]['s'] + es[j]['s'])
                    try:
                        sol_off, sag_off = koridor.lateral_bounds(
                            boat_forward_m + s_orta)
                    except Exception:
                        sol_off, sag_off = self.nominal_half_m, -self.nominal_half_m
                    room_sol_c = sol_off - (d_hi + r) - marj
                    room_sag_c = (d_lo - r) - sag_off - marj
                    if room_sol_c <= 0.0 and room_sag_c <= 0.0:
                        signs[ki_] = signs[kj_] = 0     # küme infeasible
                        if min(es[i]['s'], es[j]['s']) <= self.STATION_TRIGGER_M:
                            station_keep = True
                        continue
                    ortak = +1 if room_sol_c >= room_sag_c else -1
                    signs[ki_] = signs[kj_] = ortak
                    # commit state'i senkron tut (histerezis çözücüyle savaşmasın)
                    self._lane_signs[ki_] = self._lane_signs[kj_] = ortak
            # feasible listesi signs ile senkron (sıra engeller_ufukta ile aynı)
            feasible = [(bid, signs.get(self._buoy_key(es[k]['obs']), s0), rs, rg)
                        for k, (bid, s0, rs, rg) in enumerate(feasible)]

        return signs, station_keep, feasible

    def _histerezis_uygula_engel(self, key, tercih):
        """Tek engel için histerezisli şerit commit (global _histerezis_uygula'nın
        per-id muadili). Gereksiz çapraz geçişi (zigzag) engeller: farklı taraf
        en az ``lane_histerezis`` ardışık tik onaylanmadan commit edilmez."""
        commit = self._lane_signs.get(key, 0)
        if commit == 0:
            # İlk karar → hemen commit
            self._lane_signs[key] = tercih
            self._lane_aday_dict[key] = 0
            self._lane_aday_sayac_dict[key] = 0
            return tercih
        if tercih == commit:
            # Mevcut taraf doğrulandı → aday sıfırla
            self._lane_aday_dict[key] = 0
            self._lane_aday_sayac_dict[key] = 0
            return commit
        # Farklı taraf isteniyor → aday sayacını ilerlet
        if tercih == self._lane_aday_dict.get(key, 0):
            self._lane_aday_sayac_dict[key] = \
                self._lane_aday_sayac_dict.get(key, 0) + 1
        else:
            self._lane_aday_dict[key] = tercih
            self._lane_aday_sayac_dict[key] = 1
        if self._lane_aday_sayac_dict[key] >= self.lane_histerezis:
            self._lane_signs[key] = tercih
            self._lane_aday_dict[key] = 0
            self._lane_aday_sayac_dict[key] = 0
        return self._lane_signs[key]

    # =====================================================================
    # RAISED-COSINE ÇIKINTI
    # =====================================================================
    def _raised_cosine_bump(self, s, s_obs, amplitude, width):
        """s_obs merkezli, width genişliğinde, amplitude tepeli yumuşak çıkıntı.

        δ_bump(s) = amplitude · ½·(1 + cos(π·x)),  x = (s−s_obs)/(width/2),
                    |s−s_obs| ≤ width/2; aksi 0.

        Tepe MERKEZDE (s=s_obs → amplitude), kenarlarda 0. (Eski pseudo
        (1−cos) merkez yerine kenarda tepe veriyordu → düzeltildi.)
        """
        yari = width / 2.0
        if yari <= 0.0 or abs(s - s_obs) > yari:
            return 0.0
        x = (s - s_obs) / yari  # ∈ [−1, 1]
        return amplitude * 0.5 * (1.0 + math.cos(math.pi * x))

    # =====================================================================
    # ELASTIC-BAND EĞRİLİK YUMUŞATMA
    # =====================================================================
    def _smooth_curvature(self, delta_profile, max_kappa, nodes=None,
                          obs_alt=None, obs_ust=None):
        """Yanal sapma profilini eğrilik-limitli yumuşat (elastic-band / ip).

        İteratif Laplacian relaxation: |κ| = |d²δ/ds²| > max_kappa olan iç
        node'ları komşu-ortalamasına doğru çek; her iterasyon SINIRLARA
        yeniden projekte et. Çift-integrasyon kayması (drift) YOK, uçlar sabit.

        Sınırlar (her node için [alt, üst]):
          - obs_alt/obs_ust verilirse (P2 çekirdek): tek-taraflı engel
            BARİYERLERİ (duvarı zaten içerir). Bariyer HARD-FLOOR → smoother
            yalnız bariyer içinde eğriliği düşürür, engele giremez (R5).
          - yoksa nodes ile: yalnız koridor duvarı (geriye-uyum eski çağrılar).
        Çakışan bariyer (lo>hi) → güvenli üst sınır (clearance ağı yakalar).
        """
        n = len(delta_profile)
        if n < 3:
            return list(delta_profile)

        h2 = self.adim_m * self.adim_m
        max_d2 = max_kappa * h2  # |δ[i-1] − 2δ[i] + δ[i+1]| ≤ max_d2

        delta = list(delta_profile)
        # Projeksiyon sınırları
        if obs_alt is not None and obs_ust is not None:
            alt = list(obs_alt)
            ust = list(obs_ust)
        elif nodes is not None:
            ust = [nd['sol_offset'] - self.clamp_marj_m for nd in nodes]
            alt = [nd['sag_offset'] + self.clamp_marj_m for nd in nodes]
        else:
            ust = [float('inf')] * n
            alt = [-float('inf')] * n

        for _ in range(self._RELAX_ITER):
            max_ihlal = 0.0
            yeni = list(delta)
            for i in range(1, n - 1):
                ikinci = delta[i - 1] - 2.0 * delta[i] + delta[i + 1]
                ihlal = abs(ikinci) - max_d2
                if ihlal > 0.0:
                    max_ihlal = max(max_ihlal, ihlal)
                    # Eğriliği max_kappa'ya indiren hedef değer
                    ort = 0.5 * (delta[i - 1] + delta[i + 1])
                    isaret = 1.0 if ikinci >= 0.0 else -1.0
                    hedef = ort + isaret * (max_d2 / 2.0)
                    yeni[i] = delta[i] + self._RELAX_BETA * (hedef - delta[i])
            # Başlangıç node'u SABİT (tekne mevcut konumdan yumuşak katılır).
            yeni[0] = delta[0]
            # Bitiş node'u SERBEST: lineer ekstrapolasyon (κ=0 doğal sınır) →
            # ufuk sonu yapay olarak centerline'a çekilmez, engel çevresindeki
            # sapma korunur (geri dönüş sonraki plan döngülerinde olur).
            if n >= 3:
                yeni[-1] = 2.0 * yeni[-2] - yeni[-3]
            # Sınır projeksiyonu (bariyer + duvar; çakışmada güvenli üst sınır)
            for i in range(n):
                if alt[i] > ust[i]:
                    yeni[i] = ust[i]
                else:
                    yeni[i] = _clamp(yeni[i], alt[i], ust[i])
            delta = yeni
            if max_ihlal < 1e-4:
                break
        return delta

    # _yumusat_egrilik takma adı
    def _yumusat_egrilik(self, delta_profile, max_kappa, nodes=None):
        return self._smooth_curvature(delta_profile, max_kappa, nodes)

    # =====================================================================
    # FALLBACK / YARDIMCI
    # =====================================================================
    @staticmethod
    def _koridor_gecerli(koridor):
        """KoridorModeli.is_valid() varsa onu kullan; yoksa True varsay."""
        f = getattr(koridor, 'is_valid', None)
        if callable(f):
            try:
                return bool(f())
            except Exception:
                return False
        return True

    def _dejenere_plan(self, bot_lat, bot_lon, bot_heading, uyarilar):
        """Hiç koridor/node yok → düz ileri kısa fail-safe iz."""
        ref = []
        for s in (0.0, self.adim_m, 2.0 * self.adim_m):
            ref.append(self._bot_ileri(bot_lat, bot_lon, bot_heading, s))
        return {
            'ref_path': ref,
            'lookahead': ref[-1],
            'lookahead_idx': len(ref) - 1,
            'lane_sign': self._lane_sign,
            'engel_yok': True,
            'valid': False,
            'warnings': ';'.join(sorted(set(uyarilar))),
            'obstacles_planned': [],
            'profile_deltas': [0.0] * len(ref),
            'station_keep': False,
            'feasible_signs': [],
        }


# =========================================================================
# SMOKE-TEST  (python3 mission/yerel_planlayici.py)
# =========================================================================
if __name__ == '__main__':
    import math as _m

    GN4_LAT, GN4_LON = -33.724223, 150.679736
    COS_LAT = _m.cos(_m.radians(GN4_LAT))

    def _enu_ileri_gps(s_m, lat_off_m, heading):
        """GN4'ten heading yönünde s_m ileri + lat_off_m sol → GPS."""
        # forward birim (E,N)=(cos h, sin h); sol-birim (-sin h, cos h)
        de = _m.cos(heading) * s_m + (-_m.sin(heading)) * lat_off_m
        dn = _m.sin(heading) * s_m + (_m.cos(heading)) * lat_off_m
        return (GN4_LAT + dn / 111000.0,
                GN4_LON + de / (COS_LAT * 111000.0))

    HEAD = 0.0  # Doğu'ya bakan düz koridor (KTR §5.2)

    class _FakeKoridor:
        """Düz koridor, ±8.5 m sabit duvarlar (smoke-test stub)."""
        def is_valid(self):
            return True

        def centerline_point(self, forward_m):
            return _enu_ileri_gps(forward_m, 0.0, HEAD)

        def lateral_bounds(self, forward_m):
            return (8.5, -8.5)  # (sol>0, sag<0)

        def corridor_heading(self, forward_m=None):
            return HEAD

    _SAYAC = [0]

    class _FakeBuoy:
        def __init__(self, lat, lon, color='yellow', bid=None):
            _SAYAC[0] += 1
            self.id = _SAYAC[0] if bid is None else bid
            self.lat = lat
            self.lon = lon
            self.color = color

    def _koridor_with_half(half_m):
        """Verilen yarı genişlikte düz Doğu koridoru (smoke stub)."""
        class _K(_FakeKoridor):
            def lateral_bounds(self, forward_m):
                return (half_m, -half_m)
        return _K()

    def _clearance(plan, buoy):
        return min(gps_distance(buoy.lat, buoy.lon, p[0], p[1])
                   for p in plan['ref_path'])

    # KULLANICININ BİLDİRDİĞİ FAILURE deseni (gerçekçi ~ufuk-içi snapshot):
    # 1. engel kenara (sağ duvara) yakın → slalom (eski davranışta ÇALIŞIYOR);
    # 2. engel TAM ORTADA (centerline) → eski tek-lane KARAR VEREMİYOR, üstüne
    #    sürüyordu. Per-obstacle weaving DETERMİNİSTİK seçip kaçınmalı.
    engel_konum = [(7.0, -5.0), (16.0, 0.0)]
    engeller = [_FakeBuoy(*_enu_ileri_gps(s, d, HEAD), bid=10 + k)
                for k, (s, d) in enumerate(engel_konum)]

    koridor = _FakeKoridor()
    planlayici = YerelPlanlayici()

    bot_lat, bot_lon = GN4_LAT, GN4_LON
    plan = planlayici.plan_path(koridor, engeller, bot_lat, bot_lon, HEAD,
                                boat_forward_m=0.0)

    print('=== YerelPlanlayici smoke-test ===')
    print('valid          :', plan['valid'])
    print('warnings       :', repr(plan['warnings']))
    print('lane_sign      :', plan['lane_sign'], '(+1 sol, -1 sag)')
    print('engel_yok      :', plan['engel_yok'])
    print('station_keep   :', plan['station_keep'])
    print('feasible_signs :', [(b, s) for (b, s, _rs, _rg) in
                               plan['feasible_signs']])
    print('ufukta engel   :', len(plan['obstacles_planned']))
    print('ref_path node  :', len(plan['ref_path']))
    print('lookahead_idx  :', plan['lookahead_idx'])
    print('ref_path[0]    : (%.7f, %.7f)' % plan['ref_path'][0])
    print('ref_path[-1]   : (%.7f, %.7f)' % plan['ref_path'][-1])
    print('lookahead      : (%.7f, %.7f)' % plan['lookahead'])

    deltas = plan['profile_deltas']
    print('delta profili  :', ' '.join('%+.2f' % d for d in deltas))
    print('max|delta|     : %.3f m' % max(abs(d) for d in deltas))

    # Koridor containment kontrolü (±8.5 − 3.3 = ±5.2 m sınır)
    sinir = 8.5 - (3.0 + 0.3)
    icinde = all(-sinir - 1e-6 <= d <= sinir + 1e-6 for d in deltas)
    print('containment OK : %s  (|delta| <= %.2f m)' % (icinde, sinir))

    # Eğrilik: max |d²δ/ds²|. κ_max (0.22) KONFOR hedefidir; tek-taraflı bariyer
    # tasarımında ÇOK YAKIN/derin centerline engelde κ fiziksel sınıra (yumuşak
    # USV dönüşü ~R 2 m, κ≈0.5) çıkar — clearance ÖNCELİKLİDİR (R5 > konfor).
    # KAPI: fiziksel üst sınır (KAPPA_PHYS=0.6 → R 1.7 m, USV rahat döner).
    KAPPA_PHYS = 0.6
    adim = planlayici.adim_m
    max_k = 0.0
    for i in range(1, len(deltas) - 1):
        k = abs(deltas[i - 1] - 2 * deltas[i] + deltas[i + 1]) / (adim * adim)
        max_k = max(max_k, k)
    print('max egrilik    : %.4f rad/m  (konfor %.2f, fiziksel kapı %.2f)  -> %s'
          % (max_k, planlayici.kappa_max, KAPPA_PHYS,
             'OK' if max_k <= KAPPA_PHYS + 1e-3 else 'IHLAL'))

    # Clearance: planlanan yolun her engele en yakın mesafesi
    print('--- engel açıklıkları (planlanan yol) ---')
    for k, eng in enumerate(engeller):
        en_yakin = min(gps_distance(eng.lat, eng.lon, p[0], p[1])
                       for p in plan['ref_path'])
        print('  engel %d (s=%.0f): en yakin %.2f m'
              % (k, engel_konum[k][0], en_yakin))

    # Histerezis: art arda plan çağrılarında şerit kararlı mı?
    print('--- histerezis: 5 ardışık plan ---')
    for t in range(5):
        p = planlayici.plan_path(koridor, engeller, bot_lat, bot_lon, HEAD)
        print('  tik %d  lane_sign=%+d' % (t, p['lane_sign']))

    # Engelsiz plan (düz centerline takibi beklenir)
    print('--- engelsiz plan ---')
    p0 = planlayici.plan_path(koridor, [], bot_lat, bot_lon, HEAD)
    print('  engel_yok=%s  max|delta|=%.3f  lane_sign=%+d  station_keep=%s'
          % (p0['engel_yok'], max(abs(d) for d in p0['profile_deltas']),
             p0['lane_sign'], p0['station_keep']))

    # =================================================================
    # PER-OBSTACLE WEAVING SENARYOLARI (T1 kök çözüm kanıtı)
    # =================================================================
    MARJ_BEKLENEN = 3.0  # guvenli_marj_m

    def _senaryo(ad, konumlar, half_m=8.5, id0=100):
        """konumlar: [(s, d)]; her engele ayrı id; tek-tik plan döndür."""
        kor = _koridor_with_half(half_m)
        pl = YerelPlanlayici(nominal_yari_genislik_m=half_m)
        bys = [_FakeBuoy(*_enu_ileri_gps(s, d, HEAD), bid=id0 + k)
               for k, (s, d) in enumerate(konumlar)]
        p = pl.plan_path(kor, bys, GN4_LAT, GN4_LON, HEAD)
        print('--- %s ---' % ad)
        fs = {b: s for (b, s, _a, _b) in p['feasible_signs']}
        for k, (s, d) in enumerate(konumlar):
            by = bys[k]
            sg = fs.get(by.id, 0)
            cl = _clearance(p, by)
            if sg == 0:
                durum = 'STATION-KEEP (gate yok, ust katman durdurur)'
            elif cl >= 0.5:
                durum = 'OK'
            else:
                durum = 'CARPMA-RISK'
            print('  engel id=%d (s=%.0f d=%+.1f): sign=%+d  clearance=%.2f m  %s'
                  % (by.id, s, d, sg, cl, durum))
        print('  station_keep=%s  lane_sign=%+d' % (p['station_keep'], p['lane_sign']))
        return p, bys

    # 1) KENAR slalom REGRESYONU: sol-duvara yakın → SAĞ'dan; sağ-duvara yakın → SOL'dan
    _senaryo('REGRESYON kenar slalom (d=+5.5 sonra d=-5.5)',
             [(8.0, +5.5), (16.0, -5.5)])

    # 2) CENTERLINE engel: tam ortada → DETERMİNİSTİK seçim, station_keep=False
    pc, bc = _senaryo('CENTERLINE engel (d=0.0) — KARARLILIK', [(8.0, 0.0)])

    # 2b) Centerline kararlılığı: 6 ardışık tikte sign jitter YOK
    korc = _koridor_with_half(8.5)
    plc = YerelPlanlayici()
    bc1 = _FakeBuoy(*_enu_ileri_gps(8.0, 0.0, HEAD), bid=500)
    print('--- centerline 6-tik jitter testi (id=500) ---')
    onceki = None
    jitter = False
    for t in range(6):
        pp = plc.plan_path(korc, [bc1], GN4_LAT, GN4_LON, HEAD)
        sg = pp['feasible_signs'][0][1]
        if onceki is not None and sg != onceki:
            jitter = True
        onceki = sg
        print('  tik %d  sign=%+d  station_keep=%s' % (t, sg, pp['station_keep']))
    print('  jitter=%s  (False beklenir)' % jitter)

    # 3) ALTERNATİF (sağ-sol-sağ): HER engel AYRI sign, hepsi clearance≥marj-pay
    _senaryo('ALTERNATIF sag-sol-sag (d=-5,+5,-5)',
             [(7.0, -5.0), (12.0, +5.0), (17.0, -5.0)])

    # 4) STATION-KEEP: dar koridorda (half=3.5) centerline engel → iki taraf infeasible
    ps, _bs = _senaryo('STATION-KEEP (dar koridor half=3.5, centerline engel)',
                       [(6.0, 0.0)], half_m=3.5)
    print('  -> station_keep beklenen=True, gerçek=%s' % ps['station_keep'])

    # =================================================================
    # STRES TEST ASSERTION'LARI (defect A/D/E/G — fail → sys.exit 1)
    # =================================================================
    import sys as _sys
    print('\n=== STRES TEST (assertion) ===')
    _gecti = [True]
    _MARJ = 3.0
    _FLOOR = YerelPlanlayici._CLEARANCE_HARD_FLOOR_M  # çarpma değil dur eşiği
    KAPPA_PHYS = 0.6

    def _ck(ad, kosul):
        durum = 'PASS' if kosul else 'FAIL'
        if not kosul:
            _gecti[0] = False
        print('  [%s] %s' % (durum, ad))

    def _plan_metr(konumlar, half_m=8.5, ticks=1):
        """Çoklu tik plan; (min_clearance, max_kappa, station_keep, signs_son)."""
        kor = _koridor_with_half(half_m)
        pl = YerelPlanlayici(nominal_yari_genislik_m=half_m)
        bys = [_FakeBuoy(*_enu_ileri_gps(s, d, HEAD), bid=700 + k)
               for k, (s, d) in enumerate(konumlar)]
        p = None
        for _ in range(ticks):
            p = pl.plan_path(kor, bys, GN4_LAT, GN4_LON, HEAD)
        dl = p['profile_deltas']
        mk = max((abs(dl[i - 1] - 2 * dl[i] + dl[i + 1])
                  for i in range(1, len(dl) - 1)), default=0.0)
        mincl = min(_clearance(p, b) for b in bys)
        signs = tuple(s for (_b, s, _a, _c) in p['feasible_signs'])
        return mincl, mk, p['station_keep'], signs, bys, p

    # A) ANA KUSUR: ardışık kenar+CENTERLINE+kenar → centerline clearance >= marj
    mincl, mk, sk, _sg, bys, p = _plan_metr([(7.0, 5.0), (12.0, 0.0), (17.0, -5.0)])
    cl_center = _clearance(p, bys[1])
    _ck('A: edge+CENTERLINE+edge — centerline clearance %.2f >= marj-pay (2.9)'
        % cl_center, cl_center >= 2.9)
    _ck('A: tüm engeller çarpma-üstü (min %.2f >= %.1f)' % (mincl, _FLOOR),
        mincl >= _FLOOR)
    _ck('A: eğrilik fiziksel kapı içinde (%.3f <= %.2f)' % (mk, KAPPA_PHYS),
        mk <= KAPPA_PHYS + 1e-3)

    # A2) tek centerline engel → TAM marj (3.55) açıklık (W_BASELINE seyreltmesi yok)
    mincl, mk, sk, _sg, _by, _p = _plan_metr([(8.0, 0.0)])
    _ck('A2: tek centerline engel clearance %.2f >= 3.4 (seyreltme yok)' % mincl,
        mincl >= 3.4)

    # D) off-by-one: dar koridor(half=3.5) + centerline engel TAM s=STATION_TRIGGER_M
    plD = YerelPlanlayici(nominal_yari_genislik_m=3.5)
    trig = plD.STATION_TRIGGER_M
    bD = [_FakeBuoy(*_enu_ileri_gps(trig, 0.0, HEAD), bid=800)]
    pD = plD.plan_path(_koridor_with_half(3.5), bD, GN4_LAT, GN4_LON, HEAD)
    _ck('D: s_i == STATION_TRIGGER_M (%.1f) sınırında station_keep=True'
        % trig, pD['station_keep'] is True)

    # E) tie-break epsilon: simetrik centerline → deterministik sağ(−1), jitter yok
    mincl, mk, sk, signsE, _by, _p = _plan_metr([(9.0, 0.0)], ticks=6)
    _ck('E: simetrik centerline tie-break deterministik sağ (signs=%s)' % str(signsE),
        signsE == (-1,))

    # G) 7+ engel yoğun (5-7m aralık) — çoklu tik histerezis kararlılığı + no-crash
    big = [(6.0, 5.0), (12.0, 0.0), (17.0, -5.0), (23.0, 5.0),
           (29.0, -5.0), (35.0, 0.0), (41.0, 5.0)]
    korG = _koridor_with_half(8.5)
    plG = YerelPlanlayici(nominal_yari_genislik_m=8.5)
    bysG = [_FakeBuoy(*_enu_ileri_gps(s, d, HEAD), bid=900 + k)
            for k, (s, d) in enumerate(big)]
    prevG = None
    jitG = False
    minG = float('inf')
    for t in range(6):
        pG = plG.plan_path(korG, bysG, GN4_LAT, GN4_LON, HEAD)
        sgG = tuple(s for (_b, s, _a, _c) in pG['feasible_signs'])
        if prevG is not None and sgG != prevG:
            jitG = True
        prevG = sgG
        for b in bysG:
            cl = _clearance(pG, b)
            if cl < 18.0:          # yalnız ufuk-içi engeller anlamlı
                minG = min(minG, cl)
    _ck('G: 7-engel yoğun 6-tik histerezis JITTER YOK (signs=%s)' % str(prevG),
        jitG is False)
    _ck('G: 7-engel yoğun ufuk-içi min clearance %.2f >= %.1f (çarpma yok)'
        % (minG, _FLOOR), minG >= _FLOOR)

    # G2) zorlu sıralı sıkışma (3m aralık, zıt taraf) → çarpma DEĞİL station_keep
    mincl, mk, skT, _sg, _by, _p = _plan_metr([(7.0, 4.0), (10.0, -4.0), (13.0, 0.0)])
    _ck('G2: 3m-aralık zıt-sıkışma → station_keep=%s (çarpma yerine dur, R5)' % skT,
        skT is True)

    # REGRESYON: kenar slalom (d=±5.5) clearance korunur + dejenere/engelsiz sağlam
    mincl, _mk, _sk, _sg, _by, _p = _plan_metr([(8.0, 5.5), (16.0, -5.5)])
    _ck('REG: kenar slalom clearance %.2f >= marj (3.0)' % mincl, mincl >= 3.0)
    p0 = YerelPlanlayici().plan_path(_FakeKoridor(), [], GN4_LAT, GN4_LON, HEAD)
    _ck('REG: engelsiz plan düz (max|delta| %.3f < 0.1)'
        % max(abs(d) for d in p0['profile_deltas']),
        max(abs(d) for d in p0['profile_deltas']) < 0.1)

    print('\n=== SONUC ===',
          'TUM STRES TESTLERI PASS' if _gecti[0] else 'BAZI TESTLER FAIL')
    print('=== smoke-test bitti ===')
    _sys.exit(0 if _gecti[0] else 1)
