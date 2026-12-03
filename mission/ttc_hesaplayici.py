"""L5 TTC Hesaplayıcı — Path-relative Çarpışma Zamanı (KTR §5.2).

ÖNCEKİ BUG (düzeltildi)
-----------------------
Eski sistem TTC'yi ham ZED derinlik-hız oranı (``depth / depth_rate``) ile
KAMERA frame'inde hesaplıyordu → koridor ortasındaki engele yaklaşırken
YANLIŞ yerlerde tetikleniyordu (false-positive, gürültülü depth-rate).

YENİ YAKLAŞIM
-------------
TTC = (path üzerindeki engele ileri mesafe) ÷ (tekne ileri hızı). Engeller
Pure Pursuit lookahead vektörünün tanımladığı PATH-FRAME'e düşürülür
(s = ileri eksen, lateral = yanal). Yalnız ufuk içinde (``0 ≤ s ≤ horizon``)
ve çarpışma yolundaki engeller riske sokar. Kıvrımlı koridorda doğru
(lookahead path geometrisine uyumlu), kamera kaynaklı false-positive yok.

İŞARET / BİRİM KONVANSİYONU (tüm L2-L6 modülleriyle AYNI)
--------------------------------------------------------
- Açılar rad, ENU: 0 = Doğu, +π/2 = Kuzey.
- Yanal işaret path-frame'de: + = SOL / port, − = SAĞ / starboard.
- ENU↔GPS: de = (lon2-lon1)·cos(lat)·111000, dn = (lat2-lat1)·111000.

PURE modül: yalnız ``math`` + ``dataclass``. ROS/cv2/numpy YOK → import-safe,
smoke-test edilebilir.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

# common.geodetic ile birebir (küre yaklaşımı)
_M_PER_DEG = 111000.0

# Motor komutu → ileri hız tahmin sabiti (sim, MAX PWM ≈ ±1200 ≈ 2.5 m/s)
V_MAX_MS = 2.5


@dataclass
class TTCResult:
    """Path-relative TTC sonucu (PURE veri taşıyıcı)."""
    ttc_value: float            # saniye (inf = güvenli, çarpışma yolu yok)
    closest_obstacle_dist: float  # path-frame'de en yakın engel mesafesi (m)
    closest_s: float            # en yakın engelin ileri (path) parametresi (m)
    closest_lateral: float      # en yakın engelin yanal sapması (+sol, m)
    clearance_ahead: float      # ufuk boyu minimum yanal açıklık (m)


def estimate_forward_speed(last_motor_speed: float,
                           base_speed: float = 650.0,
                           imu_speed_ms: Optional[float] = None) -> float:
    """Tekne ileri hızını (m/s) tahmin et.

    GPS/IMU ölçümü varsa onu doğrudan kullan; yoksa basit motor modeli:
        v ≈ (|son_motor| / base_speed) · V_MAX_MS.
    """
    if imu_speed_ms is not None:
        return max(0.0, float(imu_speed_ms))
    if base_speed <= 1e-6:
        return 0.0
    speed_norm = min(1.0, max(0.0, abs(last_motor_speed) / base_speed))
    return speed_norm * V_MAX_MS


def calculate_ttc_path(path_obstacles: List[Tuple[float, float, str]],
                       boat_lat: float, boat_lon: float, boat_heading: float,
                       boat_forward_speed_ms: float,
                       lookahead_lat: float, lookahead_lon: float,
                       horizon_m: float = 15.0) -> TTCResult:
    """Path-frame TTC + ufuk açıklığı.

    Args:
        path_obstacles: [(lat, lon, color), ...] — BuoyMap.get_obstacles().
        boat_lat/lon/heading: tekne pozu (heading rad, ENU 0=Doğu).
        boat_forward_speed_ms: tahmini ileri hız (m/s).
        lookahead_lat/lon: Pure Pursuit lookahead noktası (path yönü tanımlar).
        horizon_m: ileri tarama ufku (m).

    Returns:
        TTCResult — çarpışma yolundaki en yakın engele göre TTC.
    """
    # Çok yavaşsak çarpışma riski yok (sıfıra bölme koruması).
    if boat_forward_speed_ms < 0.5:
        return TTCResult(float('inf'), float('inf'), horizon_m, 0.0, horizon_m)

    cos_lat = math.cos(math.radians(boat_lat))

    # Path vektörü: tekne → lookahead (ENU, m). Dejenere ise heading'e düş.
    px = (lookahead_lon - boat_lon) * cos_lat * _M_PER_DEG
    py = (lookahead_lat - boat_lat) * _M_PER_DEG
    if math.hypot(px, py) < 0.1:
        path_bearing = boat_heading
    else:
        path_bearing = math.atan2(py, px)

    cos_b = math.cos(path_bearing)
    sin_b = math.sin(path_bearing)

    closest_obstacle_dist = float('inf')
    closest_s = horizon_m
    closest_lateral = 0.0
    min_clearance = horizon_m
    var_risk = False

    for obs in path_obstacles:
        o_lat, o_lon = obs[0], obs[1]
        # Engelin tekneye göre ENU yerel konumu (m)
        ex = (o_lon - boat_lon) * cos_lat * _M_PER_DEG
        ey = (o_lat - boat_lat) * _M_PER_DEG
        # Path-frame'e döndür: s = ileri, lateral = sol(+)
        s = ex * cos_b + ey * sin_b
        lateral = -ex * sin_b + ey * cos_b
        # Ufuk dışını (çok arkada veya çok ileride) at
        if s < -2.0 or s > horizon_m:
            continue
        var_risk = True
        dist_to_obs = math.hypot(s, lateral)
        if dist_to_obs < closest_obstacle_dist:
            closest_obstacle_dist = dist_to_obs
            closest_s = s
            closest_lateral = lateral
        if 0.0 <= s <= horizon_m:
            if abs(lateral) < min_clearance:
                min_clearance = abs(lateral)

    # TTC: yalnız önümüzdeki (s>0) en yakın engel için.
    if not var_risk or closest_s <= 0.0:
        ttc_value = float('inf')
    else:
        ttc_value = closest_s / boat_forward_speed_ms

    return TTCResult(
        ttc_value=ttc_value,
        closest_obstacle_dist=closest_obstacle_dist,
        closest_s=closest_s,
        closest_lateral=closest_lateral,
        clearance_ahead=min_clearance,
    )


class TTCCalculator:
    """Sınıf-tabanlı API (calculate_ttc_path metodu + estimate_forward_speed).

    Modül-seviye fonksiyonların ince sarmalayıcısı; eski tasarım uyumu için.
    """

    def __init__(self, horizon_m: float = 15.0):
        self.horizon_m = float(horizon_m)

    def calculate_ttc_path(self, path_obstacles, boat_lat, boat_lon,
                           boat_heading, boat_forward_speed_ms,
                           lookahead_lat, lookahead_lon) -> TTCResult:
        return calculate_ttc_path(
            path_obstacles, boat_lat, boat_lon, boat_heading,
            boat_forward_speed_ms, lookahead_lat, lookahead_lon,
            horizon_m=self.horizon_m)

    @staticmethod
    def estimate_forward_speed(last_motor_speed, base_speed=650.0,
                               gps_ground_speed_ms=None) -> float:
        return estimate_forward_speed(last_motor_speed, base_speed,
                                      gps_ground_speed_ms)


# ===========================================================================
# SMOKE TEST — python3 mission/ttc_hesaplayici.py
# ===========================================================================
if __name__ == '__main__':
    LAT0, LON0 = -33.724223, 150.679736
    COSL = math.cos(math.radians(LAT0))
    HEAD = math.pi / 2.0  # kuzeye bak

    def ileri_gps(s_m, lat_off_m=0.0, heading=HEAD):
        de = math.cos(heading) * s_m + (-math.sin(heading)) * lat_off_m
        dn = math.sin(heading) * s_m + (math.cos(heading)) * lat_off_m
        return (LAT0 + dn / 111000.0, LON0 + de / (COSL * 111000.0))

    print('=== TTC Hesaplayıcı smoke-test ===')

    # estimate_forward_speed
    v = estimate_forward_speed(650.0, 650.0)
    print(f'[v] motor=650 base=650 -> {v:.2f} m/s (≈2.5 beklenir)')
    assert abs(v - 2.5) < 1e-6
    assert abs(estimate_forward_speed(325.0, 650.0) - 1.25) < 1e-6
    assert estimate_forward_speed(0.0, 650.0, imu_speed_ms=1.7) == 1.7

    # lookahead kuzeyde 12m
    la_lat, la_lon = ileri_gps(12.0)

    # Senaryo 1: 8m önde, +0.5m sol engel → TTC = 8/2.5 = 3.2s
    obs1 = [ileri_gps(8.0, +0.5) + ('yellow',)]
    r1 = calculate_ttc_path(obs1, LAT0, LON0, HEAD, 2.5, la_lat, la_lon)
    print(f'[1] 8m önde -> ttc={r1.ttc_value:.2f}s s={r1.closest_s:.2f} '
          f'lat={r1.closest_lateral:+.2f} clear={r1.clearance_ahead:.2f}')
    assert abs(r1.ttc_value - 3.2) < 0.1
    assert abs(r1.closest_s - 8.0) < 0.2
    assert abs(r1.closest_lateral - 0.5) < 0.2

    # Senaryo 2: engel ARKADA (-5m) → çarpışma riski yok (inf)
    obs2 = [ileri_gps(-5.0, 0.0) + ('yellow',)]
    r2 = calculate_ttc_path(obs2, LAT0, LON0, HEAD, 2.5, la_lat, la_lon)
    print(f'[2] 5m arkada -> ttc={r2.ttc_value} (inf beklenir)')
    assert r2.ttc_value == float('inf')

    # Senaryo 3: düşük hız (<0.5) → inf (sıfıra bölme koruması)
    r3 = calculate_ttc_path(obs1, LAT0, LON0, HEAD, 0.2, la_lat, la_lon)
    print(f'[3] yavas (0.2 m/s) -> ttc={r3.ttc_value} (inf beklenir)')
    assert r3.ttc_value == float('inf')

    # Senaryo 4: ufuk dışı (20m > 15m horizon) → risk yok
    obs4 = [ileri_gps(20.0, 0.0) + ('yellow',)]
    r4 = calculate_ttc_path(obs4, LAT0, LON0, HEAD, 2.5, la_lat, la_lon)
    print(f'[4] 20m (ufuk disi) -> ttc={r4.ttc_value} (inf beklenir)')
    assert r4.ttc_value == float('inf')

    # Senaryo 5: iki engel, en yakını (6m) seçilmeli
    obs5 = [ileri_gps(11.0, 0.0) + ('yellow',),
            ileri_gps(6.0, -0.3) + ('yellow',)]
    r5 = calculate_ttc_path(obs5, LAT0, LON0, HEAD, 2.5, la_lat, la_lon)
    print(f'[5] iki engel -> en yakin s={r5.closest_s:.2f} ttc={r5.ttc_value:.2f}s')
    assert abs(r5.closest_s - 6.0) < 0.3

    print('=== TUM ASSERT GECTI ===')
