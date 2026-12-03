"""L2 Korridor Modeli — Egri koridorun turuncu dubalardan cikarilmasi.

KTR §3.2 mission/ — Parkur 2 (17.5m egri koridor, sari engeller merkez hatta)
icin turuncu duba ciftlerinden SOL/SAG duvar polyline'lari + CENTERLINE +
yerel tanjent (heading) + genislik profili uretir. L3 Yerel Planlayici'nin
"tahmini iz" referansini bu modul saglar.

YAKLASIM: Turuncu dubalari bot-frame yanal isarete gore sol(+)/sag(-) duvara
ayir; RANSAC dayanikli polyline (quadratic) fit; tek-duvar gorulurse digerini
nominal genislikten kestir (fallback); hicbiri yoksa bot_heading yonunde duz
nominal koridora dus.

ISARET/BIRIM KONVANSIYONU (tum P2 modulleriyle AYNI):
  - ENU acilari radyan, 0=Dogu, +pi/2=Kuzey.
  - lateral isareti: + = SOL/port, - = SAG/starboard (PurePursuit.cross_track ile ayni).
  - lateral_bounds -> (sol>0, sag<0), CENTERLINE'a gore metre.
  - ENU<->GPS: de=(lon2-lon1)*cos(radians(lat))*111000, dn=(lat2-lat1)*111000.

PURE Python: yalniz math/random/dataclass/typing + common.geodetic. ROS/cv2/numpy YOK.
Bot-frame donusumu ve fitting state-siz saf matematiktir; smoke-test edilebilir.
"""
from __future__ import annotations

import math
import random
from typing import TYPE_CHECKING, List, Optional, Tuple

if __package__ in (None, ""):  # 'python3 mission/koridor_modeli.py' ile dogrudan calistirma
    import os
    import sys
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from common.geodetic import gps_bearing

if TYPE_CHECKING:  # sadece tip ipucu — runtime import yok (decoupled, import-safe)
    from mission.obstacle_map import Buoy


# ----------------------------------------------------------------------------
# PARAMETRELER (KTR §3.2 — birlesik tasarim)
# ----------------------------------------------------------------------------
RANSAC_N_ITER = 15            # Dayanikli fit iterasyonu (10-20 nokta icin yeterli)
RANSAC_INLIER_TOL_M = 0.5     # Inlier yanal toleransi (phantom jitter + fit hatasi)
POLYFIT_DEGREE = 2            # Quadratic — P2 koridor egriligi icin yeterli
WALL_MIN_POINTS = 2           # is_valid esigi: en az 2 confirmed turuncu
HORIZON_FORWARD_M = 20.0      # Model max forward (L3 ufku ~18m, ekstrapolasyon riski)
NOMINAL_HALF_WIDTH_P1_M = 12.0
NOMINAL_HALF_WIDTH_P2_M = 8.5

# Filtreler / guvenlik
FORWARD_MIN_M = -3.0          # Bu kadar arkadakini anchor olarak al, daha gerisi at
FORWARD_MAX_M = 30.0          # Cok ileri turuncuyu (ufuk otesi gurultu) at
WALL_CLAMP_MARGIN_M = 2.0     # Duvar/centerline magnitude guvenlik payi
HALF_MIN_M = 3.0              # Genislik alt siniri (koridor ~6m'den dar olmasin)

_EARTH_M_PER_DEG = 111000.0   # geodetic.py ile birebir


# ----------------------------------------------------------------------------
# Saf polinom yardimcilari (numpy'siz — kucuk sistem, normal denklemler)
# ----------------------------------------------------------------------------
def _solve_linear(A: List[List[float]], b: List[float]) -> List[float]:
    """Kucuk lineer sistemi (A x = b) kismi pivotlu Gauss ile coz."""
    n = len(b)
    # Artirilmis matris
    M = [list(A[i]) + [b[i]] for i in range(n)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(M[r][col]))
        if abs(M[piv][col]) < 1e-12:
            M[col][col] += 1e-9  # tikiz regularizasyon (singuler kosegen)
            piv = col
        M[col], M[piv] = M[piv], M[col]
        pv = M[col][col]
        for r in range(n):
            if r == col:
                continue
            factor = M[r][col] / pv
            for c in range(col, n + 1):
                M[r][c] -= factor * M[col][c]
    return [M[i][n] / M[i][i] for i in range(n)]


def _polyfit(xs: List[float], ys: List[float], degree: int) -> Tuple[float, List[float]]:
    """En-kucuk-kareler polinom fit. x ortalamaya gore merkezlenir (kosullanma).

    Doner: (x_mean, coeffs) — y ~= sum_j coeffs[j] * (x - x_mean)**j.
    """
    n = len(xs)
    degree = max(0, min(degree, n - 1))
    xm = sum(xs) / n
    xc = [x - xm for x in xs]
    m = degree + 1
    # Onceden hesaplanmis kuvvet toplamlari ile normal denklemler
    pow_sum = [sum(v ** k for v in xc) for k in range(2 * degree + 1)]
    A = [[pow_sum[i + j] for j in range(m)] for i in range(m)]
    B = [sum(ys[k] * (xc[k] ** i) for k in range(n)) for i in range(m)]
    coeffs = _solve_linear(A, B)
    return (xm, coeffs)


def _polyeval(model: Tuple[float, List[float]], x: float) -> float:
    """Merkezlenmis polinomu degerlendir."""
    xm, coeffs = model
    xc = x - xm
    return sum(coeffs[j] * (xc ** j) for j in range(len(coeffs)))


def _ransac_fit(points: List[Tuple[float, float]], degree: int, n_iter: int,
                tol: float, rng: random.Random):
    """RANSAC-vari dayanikli polinom fit. Doner: (model, inlier_points)."""
    n = len(points)
    sample_k = degree + 1
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    if n < sample_k:
        deg = max(0, n - 1)
        return _polyfit(xs, ys, deg), list(points)

    best_inliers: List[Tuple[float, float]] = []
    best_model: Optional[Tuple[float, List[float]]] = None
    for _ in range(n_iter):
        idx = rng.sample(range(n), sample_k)
        sx = [points[i][0] for i in idx]
        sy = [points[i][1] for i in idx]
        # Ayni forward'lu ornek dejenere fit verir — atla
        if len(set(sx)) < sample_k:
            continue
        model = _polyfit(sx, sy, degree)
        inliers = [p for p in points if abs(_polyeval(model, p[0]) - p[1]) <= tol]
        if len(inliers) > len(best_inliers):
            best_inliers = inliers
            best_model = model

    if best_model is None or len(best_inliers) < sample_k:
        # RANSAC basarisiz — tum noktalarla dus
        return _polyfit(xs, ys, min(degree, n - 1)), list(points)

    # Inlier kume uzerinde nihai en-kucuk-kareler fit
    fx = [p[0] for p in best_inliers]
    fy = [p[1] for p in best_inliers]
    deg = min(degree, len(best_inliers) - 1)
    return _polyfit(fx, fy, deg), best_inliers


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


# ----------------------------------------------------------------------------
# KORIDOR MODELI
# ----------------------------------------------------------------------------
class KoridorModeli:
    """Turuncu dubalardan egri koridor modeli (L2).

    Sol/sag duvar lateral(forward) polinomlari, centerline, yerel tanjent ve
    genislik profili. Tek-duvar -> nominal fallback; hic duba -> bot_heading
    yonunde duz nominal koridor.
    """

    def __init__(self, turuncu_dubalar: "List[Buoy]", bot_lat: float, bot_lon: float,
                 bot_heading: float, nominal_yari_genislik_m: float = NOMINAL_HALF_WIDTH_P2_M,
                 sol_dubalar=None, sag_dubalar=None):
        self.bot_lat0 = bot_lat
        self.bot_lon0 = bot_lon
        self.bot_heading0 = bot_heading
        self.nominal = float(nominal_yari_genislik_m)
        self.max_forward = HORIZON_FORWARD_M
        self._cos_lat0 = math.cos(math.radians(bot_lat))
        self._rng = random.Random(12345)  # determinist RANSAC (test edilebilir)

        # AŞAMA 1: bot-frame donusumu + sol/sag ayrim
        sol_pts: List[Tuple[float, float]] = []   # (forward, lateral>0)
        sag_pts: List[Tuple[float, float]] = []   # (forward, lateral<0)
        lateral_max = self.nominal * 2.5
        cos_h = math.cos(bot_heading)
        sin_h = math.sin(bot_heading)

        def _proj(b):
            dx_enu = (b.lon - bot_lon) * _EARTH_M_PER_DEG * self._cos_lat0   # dogu
            dy_enu = (b.lat - bot_lat) * _EARTH_M_PER_DEG                    # kuzey
            return (dx_enu * cos_h + dy_enu * sin_h,      # forward
                    -dx_enu * sin_h + dy_enu * cos_h)     # lateral (+ = sol)

        if sol_dubalar is not None or sag_dubalar is not None:
            # v6 LATCH: sol/sag sınıfı ÇAĞIRANDAN gelir (SABİT-GN ekseni majority-vote) → tekne
            # kayınca sınıf FLIP OLMAZ (per-tick bot-anchored lateral>=0 flip'i = flicker'ın kökü).
            # Fit yine bot-frame'de (downstream centerline math'i BOZULMAZ); yalnız SIGN kilitli.
            for b in (sol_dubalar or []):
                f, lat = _proj(b)
                if FORWARD_MIN_M <= f <= FORWARD_MAX_M and abs(lat) <= lateral_max:
                    sol_pts.append((f, lat))
            for b in (sag_dubalar or []):
                f, lat = _proj(b)
                if FORWARD_MIN_M <= f <= FORWARD_MAX_M and abs(lat) <= lateral_max:
                    sag_pts.append((f, lat))
        else:
            # ESKİ bot-anchored split (geriye-uyum; smoke-test Senaryo 1-5 aynen geçer)
            for b in (turuncu_dubalar or []):
                forward, lateral = _proj(b)
                if forward < FORWARD_MIN_M or forward > FORWARD_MAX_M:
                    continue
                if abs(lateral) > lateral_max:                              # baska koridor/gurultu
                    continue
                if lateral >= 0.0:
                    sol_pts.append((forward, lateral))
                else:
                    sag_pts.append((forward, lateral))

        sol_pts.sort()
        sag_pts.sort()
        self._usable = len(sol_pts) + len(sag_pts)
        self.valid = self._usable >= WALL_MIN_POINTS

        # AŞAMA 2: dayanikli polyline fit (her duvar bagimsiz)
        self._left = self._fit_wall(sol_pts)
        self._right = self._fit_wall(sag_pts)

        # Tani/loglama icin sakla
        self.n_sol = len(sol_pts)
        self.n_sag = len(sag_pts)

    # ----- fabrika (iki tasarimi birlestiren alias) -------------------------
    @classmethod
    def from_buoys(cls, turuncu_dubalar: "List[Buoy]", bot_lat: float, bot_lon: float,
                   bot_heading: float,
                   nominal_yari_genislik_m: float = NOMINAL_HALF_WIDTH_P2_M) -> "KoridorModeli":
        """__init__ alias — diger tasarimdaki from_buoys API'siyle uyum."""
        return cls(turuncu_dubalar, bot_lat, bot_lon, bot_heading, nominal_yari_genislik_m)

    # ----- ic: tek duvar fit ------------------------------------------------
    def _fit_wall(self, points: List[Tuple[float, float]]) -> Optional[dict]:
        """Bir duvar nokta kumesini polinoma fit et. Bos -> None (eksik duvar)."""
        if not points:
            return None
        n = len(points)
        if n >= 3:
            model, used = _ransac_fit(points, POLYFIT_DEGREE, RANSAC_N_ITER,
                                      RANSAC_INLIER_TOL_M, self._rng)
        elif n == 2:
            model = _polyfit([p[0] for p in points], [p[1] for p in points], 1)  # cizgi
            used = points
        else:  # n == 1: tek nokta -> sabit (yatay) duvar cizgisi
            model = _polyfit([points[0][0]], [points[0][1]], 0)
            used = points
        return {
            'model': model,
            'fmin': min(p[0] for p in used),
            'fmax': max(p[0] for p in used),
            'n': n,
            'used': len(used),
        }

    def _raw_wall_value(self, side: str, forward_m: float) -> Optional[float]:
        """Fit edilmis duvarin lateral degeri (None = o tarafta hic nokta yok).

        Sinirli ekstrapolasyon: forward, fit veri araligina clamp edilir
        (quadratic'in veri disinda patlamasini onler).
        """
        w = self._left if side == 'left' else self._right
        if w is None:
            return None
        fe = _clamp(forward_m, w['fmin'], w['fmax'])
        val = _polyeval(w['model'], fe)
        lim = self.nominal + WALL_CLAMP_MARGIN_M
        return _clamp(val, -lim, lim)

    def _wall_value(self, side: str, forward_m: float) -> float:
        """Duvar lateral degeri — eksikse nominal genislikten kestir (fallback)."""
        v = self._raw_wall_value(side, forward_m)
        if v is not None:
            return v
        other = 'right' if side == 'left' else 'left'
        ov = self._raw_wall_value(other, forward_m)
        if ov is not None:
            # AŞAMA 3: tek-duvar fallback. sol = sag + 2*nominal ; sag = sol - 2*nominal
            return ov + (2.0 * self.nominal if side == 'left' else -2.0 * self.nominal)
        # Hicbir duvar yok: bot_heading yonunde duz nominal koridor
        return self.nominal if side == 'left' else -self.nominal

    def _center_and_half(self, forward_m: float) -> Tuple[float, float]:
        """Verilen forward'da (centerline_lateral, yari_genislik) — clamp edilmis."""
        wl = self._wall_value('left', forward_m)
        wr = self._wall_value('right', forward_m)
        center = 0.5 * (wl + wr)
        half = 0.5 * (wl - wr)
        half = _clamp(half, HALF_MIN_M, self.nominal + WALL_CLAMP_MARGIN_M)
        center = _clamp(center, -(self.nominal + WALL_CLAMP_MARGIN_M),
                        self.nominal + WALL_CLAMP_MARGIN_M)
        return center, half

    def _botframe_to_gps(self, forward: float, lateral: float) -> Tuple[float, float]:
        """Bot-frame (forward, lateral>0=sol) -> GPS (lat, lon)."""
        ch = math.cos(self.bot_heading0)
        sh = math.sin(self.bot_heading0)
        east = forward * ch - lateral * sh
        north = forward * sh + lateral * ch
        lat = self.bot_lat0 + north / _EARTH_M_PER_DEG
        lon = self.bot_lon0 + east / (_EARTH_M_PER_DEG * self._cos_lat0)
        return lat, lon

    # ----- KAMU API ---------------------------------------------------------
    def is_valid(self) -> bool:
        """>=2 confirmed turuncu var mi (gercek model). Degilse fallback bounds."""
        return self.valid

    def lateral_bounds(self, forward_m: float) -> Tuple[float, float]:
        """(sol_offset>0, sag_offset<0) — CENTERLINE'a gore metre, duvara clamp.

        L3 planlayici delta(s) offset'ini bu araliga clamp eder.
        """
        _, half = self._center_and_half(forward_m)
        return (half, -half)

    def bot_lateral_offset(self, forward_m: float = 0.0) -> float:
        """Teknenin (bot-frame orijini) centerline'a gore ISARETLI yanal mesafesi.

        + = tekne centerline'in SOLUNDA. Model her tick bot-relative kuruldugu
        icin tekne lateral=0 → offset = -centerline_lateral. Hard boundary
        guard (F1c) bunu kullanir; GPS/segment frame'inden BAGIMSIZ oldugu icin
        fallback (tek-duvar) durumda da gecerlidir.
        """
        center, _ = self._center_and_half(forward_m)
        return -center

    def has_wall_evidence(self) -> bool:
        """Guard'in anlamli calisabilmesi icin en az 1 gercek turuncu duvar
        noktasi var mi (fallback nominal degil). En az bir gercek duvar yoksa
        offset=0 anlamsizdir → guard susturulmali (yanlis merkeze-cekme onlenir).
        """
        return (self.n_sol + self.n_sag) >= 1

    def centerline_point(self, forward_m: float) -> Tuple[float, float]:
        """Koridor merkez noktasinin GPS koordinati (forward mesafede)."""
        center, _ = self._center_and_half(forward_m)
        return self._botframe_to_gps(forward_m, center)

    def corridor_heading(self, forward_m: Optional[float] = None) -> float:
        """Forward'da koridor tanjenti (rad, ENU). L4 Pure Pursuit referans yonu."""
        if forward_m is None:
            forward_m = self.max_forward * 0.25  # ufuk ortasina yakin varsayilan
        eps = 1.0 if forward_m > 5.0 else 0.5
        f1 = max(0.0, forward_m - eps)
        f2 = forward_m + eps
        if f2 - f1 < 1e-3:
            f2 = f1 + 0.5
        p1 = self.centerline_point(f1)
        p2 = self.centerline_point(f2)
        return gps_bearing(p1[0], p1[1], p2[0], p2[1])

    def corridor_width_profile(self) -> List[Tuple[float, float]]:
        """1m adimla (forward, genislik) profili. Dar bogazlari tespit eder."""
        profile = []
        for fwd in range(0, int(self.max_forward) + 1):
            sol, sag = self.lateral_bounds(float(fwd))
            profile.append((float(fwd), sol - sag))  # genislik = sol + |sag|
        return profile


# ============================================================================
# SMOKE TEST
# ============================================================================
if __name__ == "__main__":
    import math as _m

    class _Duba:
        """Buoy duck-type (smoke-test icin minimal)."""
        def __init__(self, lat, lon, color='orange'):
            self.lat = lat
            self.lon = lon
            self.color = color

    LAT0, LON0 = -33.724223, 150.679736
    COSL = _m.cos(_m.radians(LAT0))

    def bf_to_gps(forward, lateral, heading, lat0=LAT0, lon0=LON0):
        """Bot-frame -> GPS (test girdisi uretimi; modulun tersi)."""
        ch, sh = _m.cos(heading), _m.sin(heading)
        east = forward * ch - lateral * sh
        north = forward * sh + lateral * ch
        return (lat0 + north / 111000.0, lon0 + east / (111000.0 * COSL))

    HEAD = _m.pi / 2.0  # kuzeye bakiyor
    HALF = 8.5

    # --- Senaryo 1: iki duvar + hafif egrilik + 1 phantom outlier ----------
    dubalar = []
    for f in (4.0, 9.0, 14.0, 19.0):
        curve = 0.01 * f * f  # hafif sola kayan koridor
        dubalar.append(_Duba(*bf_to_gps(f, +HALF + curve, HEAD)))   # sol duvar
        dubalar.append(_Duba(*bf_to_gps(f, -HALF + curve, HEAD)))   # sag duvar
    # phantom (RANSAC reddetmeli): sol duvarda 12m'de lateral +18
    dubalar.append(_Duba(*bf_to_gps(12.0, +18.0, HEAD)))

    km = KoridorModeli.from_buoys(dubalar, LAT0, LON0, HEAD, nominal_yari_genislik_m=HALF)
    print("=== Senaryo 1: iki duvar + outlier ===")
    print(f"is_valid={km.is_valid()}  n_sol={km.n_sol} n_sag={km.n_sag} usable={km._usable}")
    for f in (5.0, 10.0, 15.0):
        sol, sag = km.lateral_bounds(f)
        clat, clon = km.centerline_point(f)
        head_deg = _m.degrees(km.corridor_heading(f))
        # centerline'in bot-frame lateral'ini geri cikar (dogrulama)
        de = (clon - LON0) * 111000.0 * COSL
        dn = (clat - LAT0) * 111000.0
        c_lat_bf = -de * _m.sin(HEAD) + dn * _m.cos(HEAD)
        c_fwd_bf = de * _m.cos(HEAD) + dn * _m.sin(HEAD)
        print(f"  f={f:4.1f}  bounds=({sol:+.2f},{sag:+.2f}) genislik={sol - sag:.2f} "
              f"center_lat_bf={c_lat_bf:+.2f} center_fwd_bf={c_fwd_bf:.2f} "
              f"heading={head_deg:.1f}deg")
    wp = km.corridor_width_profile()
    print(f"  width_profile[0,10,20] = {wp[0][1]:.2f}, {wp[10][1]:.2f}, {wp[20][1]:.2f}")

    # --- Senaryo 2: tek duvar (sadece sag gorunur) -> nominal fallback ------
    sag_only = [_Duba(*bf_to_gps(f, -HALF, HEAD)) for f in (5.0, 10.0, 15.0)]
    km2 = KoridorModeli.from_buoys(sag_only, LAT0, LON0, HEAD, nominal_yari_genislik_m=HALF)
    sol, sag = km2.lateral_bounds(10.0)
    clat, clon = km2.centerline_point(10.0)
    de = (clon - LON0) * 111000.0 * COSL
    c_lat_bf = -de * _m.sin(HEAD) + (clat - LAT0) * 111000.0 * _m.cos(HEAD)
    print("=== Senaryo 2: tek duvar (sag) -> nominal fallback ===")
    print(f"  is_valid={km2.is_valid()}  bounds=({sol:+.2f},{sag:+.2f}) "
          f"genislik={sol - sag:.2f} center_lat_bf={c_lat_bf:+.2f} (≈0 beklenir)")

    # --- Senaryo 3: hic duba yok -> duz nominal koridor (bot_heading) -------
    km3 = KoridorModeli.from_buoys([], LAT0, LON0, HEAD, nominal_yari_genislik_m=HALF)
    sol, sag = km3.lateral_bounds(10.0)
    print("=== Senaryo 3: bos -> fallback ===")
    print(f"  is_valid={km3.is_valid()}  bounds=({sol:+.2f},{sag:+.2f}) "
          f"heading={_m.degrees(km3.corridor_heading(10.0)):.1f}deg "
          f"(bot_heading={_m.degrees(HEAD):.1f} beklenir)")

    # --- Senaryo 4: tek gate cifti (1 sol + 1 sag) -------------------------
    gate = [_Duba(*bf_to_gps(8.0, +HALF, HEAD)), _Duba(*bf_to_gps(8.0, -HALF, HEAD))]
    km4 = KoridorModeli.from_buoys(gate, LAT0, LON0, HEAD, nominal_yari_genislik_m=HALF)
    sol, sag = km4.lateral_bounds(8.0)
    print("=== Senaryo 4: tek gate cifti ===")
    print(f"  is_valid={km4.is_valid()}  bounds=({sol:+.2f},{sag:+.2f}) genislik={sol - sag:.2f}")

    # --- Senaryo 5: F1c HARD BOUNDARY GUARD fallback chain (T3/R3, defect F) ---
    # gorev1_otonom F1c guard'ı (satir ~2447-2472) mapping çökse de koridor-dışı
    # GARANTİSİ vermeli. 3 fallback adımı + 3 guard durumu (merkez-dönüş / hard
    # guard / hard_stop) burada KoridorModeli + replike guard aritmetiğiyle test
    # edilir. Guard parametreleri gorev1_otonom __init__ ile birebir.
    print("=== Senaryo 5: F1c hard boundary guard fallback (T3/R3) ===")
    _P2_CENTER_DEADBAND, _P2_CENTER_KP = 4.7, 60.0
    _P2_WALL_HARD, _P2_WALL_KP, _P2_WALL_STOP = 2.5, 130.0, 1.2
    _NOMINAL = HALF
    _gecF = [True]

    def _ckF(ad, kosul):
        if not kosul:
            _gecF[0] = False
        print(f"  [{'PASS' if kosul else 'FAIL'}] {ad}")

    def _isaretli_yanal(lat, lon, rlat, rlon, rh):
        cl = _m.cos(_m.radians(rlat))
        de = (lon - rlon) * cl * 111000.0
        dn = (lat - rlat) * 111000.0
        return -de * _m.sin(rh) + dn * _m.cos(rh)

    def _guard(koridor, son_iyi, corridor_hw, lat, lon):
        """gorev1_otonom F1c guard fallback zinciri (replike)."""
        if koridor.has_wall_evidence():
            xt = koridor.bot_lateral_offset(0.0)
            hw = corridor_hw
            kaynak = 'real'
        elif son_iyi is not None:
            xt = _isaretli_yanal(lat, lon, son_iyi['lat'], son_iyi['lon'],
                                 son_iyi['heading'])
            hw = son_iyi['half']
            kaynak = 'cache'
        else:
            xt, hw, kaynak = 0.0, _NOMINAL, 'nominal'
        wall_clear = hw - abs(xt)
        merkez_donus = abs(xt) > _P2_CENTER_DEADBAND
        hard_guard = wall_clear < _P2_WALL_HARD
        hard_stop = wall_clear < _P2_WALL_STOP
        return dict(kaynak=kaynak, xt=xt, hw=hw, wall_clear=wall_clear,
                    merkez_donus=merkez_donus, hard_guard=hard_guard,
                    hard_stop=hard_stop)

    # (1) GERÇEK DUVAR (>=1 turuncu nokta): bot duvara yakın → hard_stop aktif.
    # Bot orijinde; duvarlar bot-frame'de saga kaydık → bot SOLDA (xt>0, duvara yakin).
    def _duvarlar(shift):
        ds = []
        for f in (5.0, 10.0, 15.0):
            ds.append(_Duba(*bf_to_gps(f, +HALF + shift, HEAD)))  # sol duvar
            ds.append(_Duba(*bf_to_gps(f, -HALF + shift, HEAD)))  # sag duvar
        return ds
    km_real = KoridorModeli.from_buoys(_duvarlar(-7.6), LAT0, LON0, HEAD,
                                       nominal_yari_genislik_m=HALF)
    sol0, sag0 = km_real.lateral_bounds(0.0)
    g1 = _guard(km_real, None, 0.5 * (sol0 - sag0), LAT0, LON0)
    print(f"  (1) gercek duvar: is_valid={km_real.is_valid()} "
          f"has_wall={km_real.has_wall_evidence()} {g1}")
    _ckF("(1) gercek duvar branch'i secildi (kaynak=real)", g1['kaynak'] == 'real')
    _ckF("(1) bot duvara yakin → hard_guard + hard_stop aktif",
         g1['hard_guard'] and g1['hard_stop'])
    _ckF("(1) merkeze-donus aktif (|xt|>deadband)", g1['merkez_donus'])

    # (1b) TEK turuncu nokta (is_valid=False AMA has_wall_evidence=True):
    # guard yine GERÇEK offset kullanir (T3: is_valid'e DEĞİL has_wall'a baglı).
    km_tek = KoridorModeli.from_buoys([_Duba(*bf_to_gps(8.0, -HALF, HEAD))],
                                      LAT0, LON0, HEAD, nominal_yari_genislik_m=HALF)
    g1b = _guard(km_tek, None, HALF, LAT0, LON0)
    _ckF("(1b) tek-nokta: is_valid=False ama guard real kullanir (T3)",
         km_tek.is_valid() is False and km_tek.has_wall_evidence() is True
         and g1b['kaynak'] == 'real')

    # (2) MAPPING ÇÖKTÜ (0 turuncu → has_wall_evidence=False) + SON-İYİ cache var:
    # guard cache çizgisine göre xt hesaplar. Bot cache-centerline'ın 7.7m solunda.
    km_bos = KoridorModeli.from_buoys([], LAT0, LON0, HEAD,
                                      nominal_yari_genislik_m=HALF)
    # cache centerline: bot'tan 7.7m SAĞDA (bot 7.7m solda → xt≈+7.7, hard_stop)
    cl_lat, cl_lon = bf_to_gps(0.0, -7.7, HEAD)
    son_iyi = {'lat': cl_lat, 'lon': cl_lon, 'heading': HEAD, 'half': HALF}
    g2 = _guard(km_bos, son_iyi, HALF, LAT0, LON0)
    print(f"  (2) mapping cokuk + cache: has_wall={km_bos.has_wall_evidence()} {g2}")
    _ckF("(2) cache branch'i secildi (kaynak=cache, mapping cokuk)",
         g2['kaynak'] == 'cache')
    _ckF("(2) cache xt ~ +7.7m (bot cache-centerline solunda)",
         abs(g2['xt'] - 7.7) < 0.3)
    _ckF("(2) mapping cokse de hard_stop aktif (R3: containment garanti)",
         g2['hard_stop'])

    # (3) TAM KÖR (mapping çökük + cache yok): guard pasif AMA nominal mutlak sınır.
    g3 = _guard(km_bos, None, HALF, LAT0, LON0)
    _ckF("(3) tam kor: nominal branch (kaynak=nominal, xt=0, guard pasif)",
         g3['kaynak'] == 'nominal' and g3['xt'] == 0.0
         and not g3['hard_stop'] and not g3['merkez_donus'])
    _ckF("(3) tam kor: nominal yari-genislik mutlak sınır olarak korunur",
         abs(g3['wall_clear'] - _NOMINAL) < 1e-9)

    # (4) cache MERKEZDE (bot centerline'da): guard pasif (deadband içi, dışarı yok)
    cl2_lat, cl2_lon = bf_to_gps(0.0, 0.0, HEAD)
    g4 = _guard(km_bos, {'lat': cl2_lat, 'lon': cl2_lon, 'heading': HEAD,
                         'half': HALF}, HALF, LAT0, LON0)
    _ckF("(4) cache merkezde: guard pasif (xt≈0, hard_stop yok)",
         abs(g4['xt']) < 0.2 and not g4['hard_stop'])

    print("=== SONUC F1c ===",
          "TUM GUARD TESTLERI PASS" if _gecF[0] else "BAZI TESTLER FAIL")
    if not _gecF[0]:
        import sys as _sysF
        _sysF.exit(1)
    print("SMOKE TEST OK")
