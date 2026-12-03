"""GPS / aci yardimcilari (KTR §3.2 Sekil 12, common/).

Saf fonksiyonlar — dis bagimlilik yok (sadece math).
Eski yer: gorev1_otonom.py satir 43-70.
"""
import math


def normalize_angle(angle):
    """Aciyi [-pi, pi] araligina normalize et."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def quaternion_to_yaw(x, y, z, w):
    """Quaternion'dan yaw acisini cikar (ENU: 0=Dogu, pi/2=Kuzey)."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def gps_distance(lat1, lon1, lat2, lon2):
    """Iki GPS noktasi arasi mesafe (metre)."""
    dy = lat2 - lat1
    dx = (lon2 - lon1) * math.cos(math.radians(lat1))
    return math.sqrt(dx ** 2 + dy ** 2) * 111000.0


def gps_bearing(lat1, lon1, lat2, lon2):
    """Nokta 1'den 2'ye yon acisi (radyan, ENU)."""
    dy = lat2 - lat1
    dx = (lon2 - lon1) * math.cos(math.radians(lat1))
    return math.atan2(dy, dx)
