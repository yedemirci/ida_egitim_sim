"""APF (Artificial Potential Field) — engel kaçınma (KTR §3.2.3 + §5.4.4).

Onaylı sarı dubalar (BuoyMap.get_obstacles) itici alan; hedef WP çekici
alan üretir. Bileşke kuvvet → tekne yön/hız komutuna ek olarak uygulanır.

Mevcut Pure Pursuit + PID akışı bozulmaz; APF "yumuşak düzeltme" verir.
Yerel minimum (bileşke kuvvet ~0, fakat engel hâlâ yakında) tespit edildiğinde
REVERSE state tetiklenebilir → çıkmaza saplanmayı önler.

Algoritma referansı: O. Khatib, "Real-Time Obstacle Avoidance for
Manipulators and Mobile Robots" (1986) — KTR Kaynak [5].

Dış bağımlılık: math. (BuoyMap dış parametre olarak alınır.)
"""
import math


class APF:
    """Artificial Potential Field engel kaçınma.

    Parametreler dış istek ile YAML'a çekilebilir; varsayılanlar sim için
    ayarlandı.

    Çıktı (dict):
      turn_offset       : tekne yönüne uygulanacak ek dönüş (rad, + sol)
      speed_factor      : tabandan çıkarılacak hız çarpanı (0–1)
      local_min         : True ise yerel min'de saplandık → REVERSE öneri
      closest_obstacle  : en yakın engel mesafesi (m, inf yoksa)
      force_magnitude   : bileşke kuvvetin büyüklüğü (debug için)
    """

    # Etki ve katsayılar (KTR §5.2 predictive kaçınma — Faz 7 güçlendirme)
    # INFLUENCE_RADIUS Pure Pursuit LD_MAX=12 ile hizalandı → engel ~11m'de
    # görülmeye, ~8m'de yana akmaya başlar (5-6m'de etrafından geçer).
    INFLUENCE_RADIUS = 11.0     # m, bu mesafenin dışındaki engeller görmezden gelinir
    K_ATT = 0.8                 # çekici alan kazancı (hedef yön)
    K_REP = 100.0               # itici alan kazancı (60→100: erken + belirgin yana itme)

    # Hız azaltma — INFLUENCE ile senkron, linear (turn+speed birlikte predictive)
    SPEED_REDUCT_RADIUS = 11.0  # m, bu mesafenin altında hız lineer azalır
    SPEED_REDUCT_MIN = 0.35     # min hız çarpanı (1.0 = engelsiz)

    # Yerel minimum (saplanma) tespiti
    LOCAL_MIN_FORCE = 0.4       # bileşke kuvvet < bu AND yakın engel var → saplandık
    LOCAL_MIN_OBST_DIST = 5.0   # m, en yakın engel bu kadar yakınsa kontrol et

    # Maks turn offset (PID'i ezmesin diye sınır)
    MAX_TURN_OFFSET = 0.70      # rad ≈ 40° (0.6→0.70: dar koridorda yeterli kaçış)

    def __init__(self, **kwargs):
        for k, v in kwargs.items():
            if hasattr(self, k):
                setattr(self, k, v)

    @staticmethod
    def _to_local_xy(ref_lat, ref_lon, lat, lon):
        """GPS → yerel ENU metre (referans noktası ref_lat/lon)."""
        cos_lat = math.cos(math.radians(ref_lat))
        de = (lon - ref_lon) * cos_lat * 111000.0
        dn = (lat - ref_lat) * 111000.0
        return de, dn

    def compute(self, boat_lat, boat_lon, boat_heading,
                target_lat, target_lon, obstacles):
        """APF bileşke kuvvet hesabı.

        Args:
            boat_lat/lon   : tekne GPS
            boat_heading   : tekne yaw (rad, ENU 0=Doğu, +pi/2=Kuzey)
            target_lat/lon : aktif hedef WP veya Pure Pursuit lookahead
            obstacles      : iterable of Buoy (sadece sarı/engel) —
                              .lat ve .lon alanlarına sahip olmalı

        Returns:
            dict (üst açıklamadaki alanlar).
        """
        # Çekici kuvvet (hedefe doğru birim vektör × K_ATT)
        tx, ty = self._to_local_xy(boat_lat, boat_lon, target_lat, target_lon)
        d_tgt = math.hypot(tx, ty)
        if d_tgt > 0.01:
            f_att_x = self.K_ATT * tx / d_tgt
            f_att_y = self.K_ATT * ty / d_tgt
        else:
            f_att_x = f_att_y = 0.0

        # İtici kuvvetler (her engelden, sadece etki yarıçapı içinde)
        f_rep_x = 0.0
        f_rep_y = 0.0
        closest = float('inf')
        n_active = 0
        for b in obstacles:
            ox, oy = self._to_local_xy(boat_lat, boat_lon, b.lat, b.lon)
            d = math.hypot(ox, oy)
            if d < 0.01:
                continue  # üstünde — anlamsız hesap
            if d < closest:
                closest = d
            if d >= self.INFLUENCE_RADIUS:
                continue  # menzil dışı
            n_active += 1
            # Klasik APF: F = K_rep * (1/d - 1/R)^2 / d^2 — engelden uzağa
            inv = (1.0 / d - 1.0 / self.INFLUENCE_RADIUS)
            magnitude = self.K_REP * (inv ** 2) / (d ** 2)
            # Birim vektör engelden tekneye (itici yön)
            f_rep_x += -magnitude * ox / d
            f_rep_y += -magnitude * oy / d

        # Bileşke kuvvet
        fx = f_att_x + f_rep_x
        fy = f_att_y + f_rep_y
        f_mag = math.hypot(fx, fy)

        # Bileşke kuvvet yönü vs tekne yönü farkı → turn_offset
        if f_mag > 0.01:
            force_bearing = math.atan2(fy, fx)  # ENU rad
            turn_offset = force_bearing - boat_heading
            # Açı normalize [-pi, pi]
            while turn_offset > math.pi:
                turn_offset -= 2 * math.pi
            while turn_offset < -math.pi:
                turn_offset += 2 * math.pi
            # Sadece itici kuvvet etkinse turn_offset uygula
            # (Pure Pursuit zaten hedefe yöneliyor; APF sadece sapmayı verir)
            if n_active == 0:
                turn_offset = 0.0
            else:
                # Maks sınır
                turn_offset = max(-self.MAX_TURN_OFFSET,
                                   min(self.MAX_TURN_OFFSET, turn_offset))
        else:
            turn_offset = 0.0

        # Hız çarpanı (en yakın engele göre)
        if closest < self.SPEED_REDUCT_RADIUS:
            ratio = closest / self.SPEED_REDUCT_RADIUS
            speed_factor = self.SPEED_REDUCT_MIN + (1.0 - self.SPEED_REDUCT_MIN) * ratio
        else:
            speed_factor = 1.0

        # Yerel minimum tespiti
        local_min = (n_active > 0
                     and f_mag < self.LOCAL_MIN_FORCE
                     and closest < self.LOCAL_MIN_OBST_DIST)

        return {
            'turn_offset': turn_offset,
            'speed_factor': speed_factor,
            'local_min': local_min,
            'closest_obstacle': closest,
            'force_magnitude': f_mag,
            'n_active_obstacles': n_active,
        }
