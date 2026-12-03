"""2D Kalman Filtresi — piksel duzleminde hedef takibi (KTR §3.2.3 + §5.5).

Kamikaze (Parkur 3) icin: hedef cerceveden cikinca 0.5-1 sn tahmin uretir.
State vektoru: [cx, cy, vx, vy]. Dis bagimlilik: numpy, time.
Eski yer: gorev1_otonom.py satir 90-140.
"""
import time
import numpy as np


class KalmanTracker2D:
    """Basit 2D Kalman Filtresi — piksel koordinatlarinda hedef takibi.
    Hedef kameradan ciksa bile tahmini konumunu 0.5-1 sn korur."""

    def __init__(self):
        self.state = np.zeros(4)  # [cx, cy, vx, vy]
        self.P = np.eye(4) * 500.0
        self.Q = np.diag([5.0, 5.0, 10.0, 10.0])    # Surec gurultusu
        self.R = np.diag([8.0, 8.0])                 # Olcum gurultusu
        self.H = np.array([[1, 0, 0, 0], [0, 1, 0, 0]], dtype=float)
        self.initialized = False
        self.last_update = 0.0
        self.confidence = 0.0

    def predict(self, dt):
        F = np.eye(4)
        F[0, 2] = dt
        F[1, 3] = dt
        self.state = F @ self.state
        self.P = F @ self.P @ F.T + self.Q

    def update(self, cx, cy):
        now = time.time()
        if self.initialized:
            dt = max(0.01, now - self.last_update)
            self.predict(dt)
        else:
            self.state = np.array([cx, cy, 0.0, 0.0])
            self.initialized = True

        z = np.array([cx, cy])
        y = z - self.H @ self.state
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        self.state += K @ y
        self.P = (np.eye(4) - K @ self.H) @ self.P
        self.last_update = now
        self.confidence = min(1.0, self.confidence + 0.15)

    def get_position(self):
        return int(self.state[0]), int(self.state[1])

    def is_tracking(self, max_lost=0.5):
        if not self.initialized:
            return False
        lost = time.time() - self.last_update
        self.confidence = max(0.0, self.confidence - lost * 0.5)
        return lost < max_lost

    def reset(self):
        self.__init__()
