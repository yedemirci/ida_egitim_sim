"""GPS + IMU bashlik/hiz birlestirme yardimcilari (KTR §3.2.1).

Mevcut sistem: IMU birincil yaw kaynagi, GPS heading yedek (GPS sadece tekne
yeterli hizdayken anlamli). Hiz yer-bazli: son N GPS ornegi arasi mesafe / sure.

Sonraki adim (Faz 5): robot_localization paketinin EKF'i ile degistirilecek
— bu helper'lar fallback olarak korunur.

Eski yer: gorev1_otonom.py get_heading() metodu + _telemetri_yaz icindeki
hiz hesabi.
"""
from common.geodetic import gps_distance


def get_heading_best(imu_received, imu_yaw, gps_heading_valid, gps_heading):
    """En iyi mevcut heading: IMU birincil, GPS yedek, hicbiri yoksa None."""
    if imu_received:
        return imu_yaw
    if gps_heading_valid:
        return gps_heading
    return None


def gps_hiz_hesapla(gps_history, min_dt=0.05):
    """GPS history deque'sinden yer-bazli hiz (m/s) hesapla.

    Args:
        gps_history: iterable of (t, lat, lon) — en az 2 ornek olmali
        min_dt: bu degerden kucuk dt'leri yok say (gurultu)

    Returns: float (m/s), bos/yetersiz history -> 0.0
    """
    if not gps_history or len(gps_history) < 2:
        return 0.0
    hist = list(gps_history)
    t0, lat0, lon0 = hist[0]
    t1, lat1, lon1 = hist[-1]
    dt = t1 - t0
    if dt <= min_dt:
        return 0.0
    return gps_distance(lat0, lon0, lat1, lon1) / dt
