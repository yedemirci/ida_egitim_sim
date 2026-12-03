"""Failsafe izleyici (KTR §3.2.5 — yazilim katmani savunmasi).

vision_emergency mantigi mevcut camera_callback icinde (perception/'a
tasinacak) — burada sadece "should_reverse_vision" tarz yardimcilar.

Eski yer: gorev1_otonom.py should_reverse_vision (devre disi dummy).
Aktif emergency tetigi camera_callback'te front_zone kontrolu ile yapilir;
bu sinif ileride REVERSE FSM tetigi veya watchdog icin genisletilecek.
"""


class FailsafeMonitor:
    """Yazilim failsafe katmani. Su an minimal — sadece eski
    should_reverse_vision yardimcisini iceriyor (KTR §5.3.4 referansi).

    Genisleme alanlari:
      * Sensor zaman damgasi watchdog'u (GPS/IMU/Kamera kesilirse)
      * TTC < esik -> REVERSE tetigi (su an inline calculate_ttc)
      * Pre-emptive REVERSE (sahanin sonuna gelirken)
    """

    def __init__(self, node=None):
        self.node = node

    def should_reverse_vision(self):
        """ZED + YOLO tabanli geri manevra kontrolu.
        DEVRE DISI: Acil kontrol camera_callback'te front_zone ile yapiliyor.
        Yan dubalari filtrelem(i)yordu, agresif false-positive uretiyordu.
        Geriye uyumluluk icin (False, 0.0) doner."""
        return False, 0.0
