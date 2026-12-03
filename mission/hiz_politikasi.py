"""L5 Hız Politikası — 6-çarpan yumuşak hız kontrolü (KTR §5.2).

YAKLAŞIM
--------
base_speed × ürün(6 çarpan) → asimetrik rate-limit rampa. Her çarpan
[~0.25, 1.0] aralığında; minimum çıkış base'in ~0.25 katı (stall yerine
yavaş ilerleme). Tüm geçişler kademeli → ANİ yavaşlama/salınım YOK
(kullanıcının "her hareket yumuşak" sert gereksinimi).

6 ÇARPAN
--------
1. ANGLE   : heading hatası büyükse yavaşla (15/35/60° kademeleri).
2. TURN    : sonraki WP'ye dönüş açısı büyükse erken yavaşla (öngörülü).
3. APPROACH: waypoint'e yaklaşırken yavaşla (son 14m).
4. CROSS   : koridor merkez sapması büyükse yavaşla (sınıra yaklaşma).
5. APF     : engel yakınlık çarpanı (L3/L6'dan; P2'de 1.0 → planlayıcı yönetir).
6. TTC     : path-relative TTC kritik eşik altındaysa lineer azalt + dar
             boğaz (clearance) bonus cezası. TTC ham depth-rate DEĞİL (eski bug).

RAMPA: hızlanma yumuşak (max_accel düşük), fren agresif (max_decel yüksek) →
motor titremesi yok ama engel emniyetinde hızlı fren.

PURE modül: yalnız ``math`` + ``time``. ROS/cv2/numpy YOK → import-safe,
smoke-test edilebilir.
"""
from __future__ import annotations

import time


class HizPolitikasi:
    """6-çarpan + asimetrik rate-limit yumuşak hız politikası (L5)."""

    def __init__(self, base_speed: float = 650.0, min_speed: float = 120.0,
                 max_accel: float = 50.0, max_decel: float = 150.0):
        self.base_speed = float(base_speed)
        self.min_speed = float(min_speed)
        self.max_accel = float(max_accel)   # PWM/s (yumuşak hızlanma)
        self.max_decel = float(max_decel)   # PWM/s (agresif fren)
        self.last_speed = float(base_speed)
        self.last_time = time.time()

    # ------------------------------------------------------------------
    def compute(self,
                angle_error_deg: float,
                turn_angle_next: float,
                distance_m: float,
                cross_track_m: float,
                corridor_hw_m: float,
                apf_speed_factor: float,
                ttc_seconds: float,
                path_clearance_m: float,
                ttc_critical_s: float = 3.0,
                speed_min_factor: float = 0.25) -> float:
        """6 çarpanı hesapla, base_speed ile çarp, rate-limit + min taban uygula.

        Returns: hız komutu (PWM motor birimi).
        """
        # --- Faktör 1: Açı hatası ---
        if angle_error_deg < 15.0:
            angle_factor = 1.0
        elif angle_error_deg < 35.0:
            angle_factor = 0.8
        elif angle_error_deg < 60.0:
            angle_factor = 0.6
        else:
            angle_factor = 0.4

        # --- Faktör 2: Sonraki dönüş (öngörülü erken yavaşlama) ---
        if turn_angle_next < 40.0:
            turn_factor = 1.0
        elif turn_angle_next < 60.0:
            turn_factor = 0.4 + 0.6 * min(1.0, distance_m / 15.0)
        else:
            turn_factor = 0.4

        # --- Faktör 3: Waypoint yaklaşma ---
        if distance_m < 14.0:
            approach_factor = 0.4 + 0.6 * min(1.0, distance_m / 8.0)
        else:
            approach_factor = 1.0

        # --- Faktör 4: Koridor sapması (yumuşak rampa) ---
        xt_ratio = min(1.0, abs(cross_track_m) / max(1.0, corridor_hw_m))
        if xt_ratio < 0.5:
            cross_factor = 1.0
        elif xt_ratio < 0.7:
            cross_factor = 0.8
        elif xt_ratio < 0.9:
            cross_factor = 0.6
        else:
            cross_factor = 0.3

        # --- Faktör 5: APF (engel yakınlığı; P2'de genelde 1.0) ---
        apf_factor = max(0.35, min(1.0, apf_speed_factor))

        # --- Faktör 6: TTC (path-relative, DOĞRU) + dar boğaz bonusu ---
        if ttc_seconds < ttc_critical_s:
            ttc_factor = max(speed_min_factor, ttc_seconds / max(ttc_critical_s, 1e-6))
        else:
            ttc_factor = 1.0
        if path_clearance_m < 3.0:
            ttc_factor *= 0.7
        elif path_clearance_m < 6.0:
            ttc_factor *= 0.85

        speed_raw = self.base_speed * (
            angle_factor * turn_factor * approach_factor
            * cross_factor * apf_factor * ttc_factor)

        # Rate-limit (yumuşak rampa) + minimum taban
        speed = self.apply_rate_limit(speed_raw)
        speed = max(self.min_speed, speed)

        self.last_speed = speed
        return speed

    # ------------------------------------------------------------------
    def apply_rate_limit(self, new_speed: float, dt: float = None) -> float:
        """Hız değişimini asimetrik sınırla (hızlanma yumuşak, fren agresif).

        dt verilmezse iç saatten hesaplanır (stateful kullanım).
        """
        now = time.time()
        if dt is None:
            dt = now - self.last_time
        self.last_time = now
        if dt <= 0.0:
            dt = 0.01

        delta = float(new_speed) - self.last_speed
        if delta > 0.0:  # hızlanma
            delta = min(delta, self.max_accel * dt)
        else:            # yavaşlama
            delta = max(delta, -self.max_decel * dt)
        return self.last_speed + delta

    def reset(self, speed: float = None):
        """Politikayı sıfırla (P2 girişinde/yeniden başlatmada)."""
        self.last_speed = float(speed) if speed is not None else self.base_speed
        self.last_time = time.time()


# ===========================================================================
# SMOKE TEST — python3 mission/hiz_politikasi.py
# ===========================================================================
if __name__ == '__main__':
    pol = HizPolitikasi(base_speed=650.0, min_speed=120.0)
    print('=== Hız Politikası smoke-test ===')

    # İlk tik: rampa artefaktı olmasın diye last_time ileri al
    pol.last_time -= 1.0

    # Senaryo 1: düz, engelsiz, uzakta → ~base hız
    s1 = pol.compute(angle_error_deg=2.0, turn_angle_next=0.0, distance_m=80.0,
                     cross_track_m=0.0, corridor_hw_m=8.5, apf_speed_factor=1.0,
                     ttc_seconds=float('inf'), path_clearance_m=15.0)
    print(f'[1] düz engelsiz   -> {s1:.0f} (base ~650 hedef, rampa ile sınırlı)')
    assert s1 > 120.0

    # Rampayı doyur (birkaç tik, dt yapay)
    for _ in range(40):
        pol.last_time -= 0.5
        s1 = pol.compute(2.0, 0.0, 80.0, 0.0, 8.5, 1.0, float('inf'), 15.0)
    print(f'[1b] rampa doygun  -> {s1:.0f} (≈650 beklenir)')
    assert abs(s1 - 650.0) < 5.0

    # Senaryo 2: büyük açı hatası (70°) → angle_factor 0.4
    pol.reset(650.0)
    for _ in range(40):
        pol.last_time -= 0.5
        s2 = pol.compute(70.0, 0.0, 80.0, 0.0, 8.5, 1.0, float('inf'), 15.0)
    print(f'[2] açı 70°        -> {s2:.0f} (≈260 beklenir)')
    assert abs(s2 - 260.0) < 10.0

    # Senaryo 3: TTC kritik (1.0s < 3.0s) → ttc_factor ~0.33
    pol.reset(650.0)
    for _ in range(40):
        pol.last_time -= 0.5
        s3 = pol.compute(2.0, 0.0, 80.0, 0.0, 8.5, 1.0, 1.0, 15.0,
                         ttc_critical_s=3.0)
    print(f'[3] TTC=1.0s       -> {s3:.0f} (≈217 beklenir)')
    assert s3 < 300.0

    # Senaryo 4: dar boğaz (clearance 2m) → ek ×0.7
    pol.reset(650.0)
    for _ in range(40):
        pol.last_time -= 0.5
        s4 = pol.compute(2.0, 0.0, 80.0, 0.0, 8.5, 1.0, float('inf'), 2.0)
    print(f'[4] dar boğaz 2m   -> {s4:.0f} (≈455 beklenir)')
    assert abs(s4 - 455.0) < 10.0

    # Senaryo 5: koridor sapması yüksek (xt/hw=0.95) → cross_factor 0.3
    pol.reset(650.0)
    for _ in range(40):
        pol.last_time -= 0.5
        s5 = pol.compute(2.0, 0.0, 80.0, 8.0, 8.5, 1.0, float('inf'), 15.0)
    print(f'[5] sapma 0.94     -> {s5:.0f} (≈195 beklenir)')
    assert s5 < 250.0

    # Senaryo 6: rate-limit — ani hız sıçraması sınırlanır
    pol.reset(300.0)
    pol.last_time = time.time()  # dt küçük
    s6 = pol.compute(2.0, 0.0, 80.0, 0.0, 8.5, 1.0, float('inf'), 15.0)
    print(f'[6] 300→ani yüksek -> {s6:.0f} (rate-limit ile küçük artış)')
    assert s6 < 360.0  # tek tikte max_accel*dt kadar artar

    # Senaryo 7: minimum taban
    pol.reset(120.0)
    for _ in range(40):
        pol.last_time -= 0.5
        s7 = pol.compute(70.0, 70.0, 2.0, 8.0, 8.5, 0.35, 0.5, 1.0)
    print(f'[7] her şey kötü   -> {s7:.0f} (min taban 120)')
    assert s7 >= 120.0

    print('=== TUM ASSERT GECTI ===')
