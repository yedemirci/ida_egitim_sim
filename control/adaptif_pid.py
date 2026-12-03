"""3-kademeli adaptif PID kontrolcusu (KTR §3.2.3 + §5.4).

Dis bagimlilik: numpy, time. Eski yer: gorev1_otonom.py satir 54-87.
"""
import time
import numpy as np


class PIDController:
    """Klasik PID + dead-zone + integral wind-up sinir.

    Adaptif kazanc (Kp/Ki/Kd) calistirma sirasinda disaridan yazilabilir
    — KTR'de aci hatasi kademesine gore 3 kademe ayarlanir (kucuk/orta/buyuk).
    """

    def __init__(self, kp, ki, kd, limit):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.limit = limit
        self.integral = 0.0
        self.last_error = 0.0
        self.last_time = time.time()

    def update(self, error, dead_zone=0.0, integral_koru=False):
        now = time.time()
        dt = max(now - self.last_time, 0.01)

        # Dead zone: kucuk hatalari yok say -> yalpa onleme
        if abs(error) < dead_zone:
            self.last_error = error
            self.last_time = now
            # F4 (integral_koru=True, yalniz P2): integrali dead-zone'da SONDURME —
            # sabit bozucu (ruzgar/akinti) trimi korunur, cikinca kaldigi yerden
            # duzeltir. Varsayilan False -> P1 davranisi bit-for-bit ayni.
            if not integral_koru:
                self.integral *= 0.95  # Integral'i de yavasca sifirla
            return 0.0

        p = self.kp * error
        self.integral = np.clip(self.integral + error * dt, -self.limit, self.limit)
        i = self.ki * self.integral
        d = self.kd * (error - self.last_error) / dt

        self.last_error = error
        self.last_time = now
        return p + i + d

    def reset(self):
        self.integral = 0.0
        self.last_error = 0.0
        self.last_time = time.time()
