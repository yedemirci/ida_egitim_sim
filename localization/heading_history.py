"""IMU heading gecmis dairesel arabellek (KTR §3.2.1 + Plan §8.6).

IMU her gelen yaw'i (t, yaw) olarak tutar; ZED kare zamanina (header.stamp)
lineer interp ile dogrudan heading verir → projeksiyon zaman-eslemeli olur,
tekne donerken duba GPS'i kaymaz.

Eski yer: gorev1_otonom.py imu_yaw_history deque + get_heading_at metodu.
"""
import math
from collections import deque


class HeadingHistory:
    """IMU yaw zaman-tarihcesi. push() ile guncellenir, get_heading_at(t)
    ile herhangi bir zaman icin yaw alinir (lineer dairesel interp)."""

    def __init__(self, maxlen=50):
        """maxlen: kac ornek tutulacak (100 Hz IMU @ 50 ornek = 0.5 sn,
        ZED 15 Hz frame'i icin yeterli — pratikte 5 sn'ye kadar buyur)."""
        self.buffer = deque(maxlen=maxlen)

    def push(self, t, yaw):
        """Yeni IMU ornegi ekle. t artimi monoton beklenir."""
        self.buffer.append((t, yaw))

    def __len__(self):
        return len(self.buffer)

    def __bool__(self):
        return bool(self.buffer)

    def get_heading_at(self, t, gps_heading=None, gps_heading_valid=False):
        """Verilen timestamp icin yaw interp et.

        Returns: (yaw_rad, source_str). source_str:
          'imu_extrapolate' — t buffer'in ilk ornek zamanindan eski
          'imu_latest'      — t buffer'in son ornek zamanindan yeni
          'imu_interp'      — iki ornek arasinda lineer interp
          'gps_fallback'    — buffer bos, GPS heading kullanildi
          'unavailable'     — hicbir kaynak yok (None doner)
        """
        if not self.buffer:
            if gps_heading_valid:
                return gps_heading, 'gps_fallback'
            return None, 'unavailable'

        hist = list(self.buffer)
        first_t, first_y = hist[0]
        last_t, last_y = hist[-1]

        if t <= first_t:
            return first_y, 'imu_extrapolate'
        if t >= last_t:
            return last_y, 'imu_latest'

        for i in range(len(hist) - 1):
            t1, y1 = hist[i]
            t2, y2 = hist[i + 1]
            if t1 <= t <= t2:
                alpha = (t - t1) / max(1e-9, t2 - t1)
                # Dairesel interp (0/2pi gecisini dogru yonet)
                sin_v = (1 - alpha) * math.sin(y1) + alpha * math.sin(y2)
                cos_v = (1 - alpha) * math.cos(y1) + alpha * math.cos(y2)
                return math.atan2(sin_v, cos_v), 'imu_interp'

        return last_y, 'imu_latest'
