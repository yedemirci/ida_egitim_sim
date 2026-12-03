"""Pure Pursuit yön kontrolü — dinamik lookahead + cross-track (KTR §3.2.3 + §5.4.4).

Mevcut "doğrudan hedef açısı" navigasyonunun yerine, segment üzerinde
ileri-bakış noktası seçilir → daha akıcı yörünge, koridor merkezinden
sapma daha az, sert kıvrımlarda salınım azalır.

Algoritma referansı: R. C. Coulter, "Implementation of the Pure Pursuit
Path Tracking Algorithm" (CMU-RI-TR-92-01, 1992) — KTR Kaynak [3].

Dış bağımlılık: math, common.geodetic.
"""
import math

from common.geodetic import gps_bearing, gps_distance, normalize_angle


class PurePursuit:
    """Pure Pursuit (Coulter 1992) — dinamik lookahead waypoint takibi.

    Lookahead mesafesi hıza göre adapte olur:
      Ld = clamp(K_LD * speed_norm, LD_MIN, LD_MAX)

    speed_norm = current_speed / base_speed (0–1 arası, dışarıdan verilir).

    Çıktı (dict):
      angle_error      : lookahead noktasına olan yön hatası (rad)
      cross_track      : segment çizgisinden yanal sapma (m, +sol/-sağ)
      lookahead_lat/lon: aktif lookahead noktasının GPS koordinatları
      lookahead_dist   : lookahead noktasına fiili mesafe (m)
      segment_remaining: hedef WP'ye kalan segment parçası (m)
    """

    # Varsayılan sabitler (sim için ayarlandı, sahada YAML'a çekilebilir)
    LD_MIN = 4.0      # m — çok yavaşken bile alt sınır (waypoint'e yapışmasın)
    LD_MAX = 12.0     # m — çok hızlıyken üst sınır (uzak hedeflere atlamasın)
    K_LD = 8.0        # lookahead kazancı (speed_norm ile çarpılır)

    def __init__(self, ld_min=None, ld_max=None, k_ld=None):
        if ld_min is not None:
            self.LD_MIN = ld_min
        if ld_max is not None:
            self.LD_MAX = ld_max
        if k_ld is not None:
            self.K_LD = k_ld
        # Son hesaplanan lookahead — debug/loglama için
        self.last_lookahead = None
        self.last_ld = 0.0

    def compute(self, current_lat, current_lon, current_heading,
                segment_start_lat, segment_start_lon,
                segment_end_lat, segment_end_lon,
                speed_norm=1.0):
        """Pure Pursuit hesap.

        Args:
            current_lat/lon: mevcut tekne GPS konumu
            current_heading: mevcut yaw (rad, ENU 0=Doğu, +pi/2=Kuzey)
            segment_start_lat/lon: parça başlangıcı (prev WP veya başlangıç)
            segment_end_lat/lon: hedef WP
            speed_norm: 0–1, mevcut hızın base'e oranı (lookahead ayarlar)

        Returns:
            dict — yukarıdaki açıklamadaki alanlar.
        """
        cos_lat = math.cos(math.radians(current_lat))

        # Segment vektörü (yerel ENU, m)
        sx = (segment_end_lon - segment_start_lon) * cos_lat * 111000.0
        sy = (segment_end_lat - segment_start_lat) * 111000.0
        seg_len = math.hypot(sx, sy)

        if seg_len < 0.01:
            # Segment dejenere (start ≈ end) — direkt hedefe bak
            ang = gps_bearing(current_lat, current_lon,
                              segment_end_lat, segment_end_lon)
            d = gps_distance(current_lat, current_lon,
                             segment_end_lat, segment_end_lon)
            self.last_lookahead = (segment_end_lat, segment_end_lon)
            self.last_ld = d
            return {
                'angle_error': normalize_angle(ang - current_heading),
                'cross_track': 0.0,
                'lookahead_lat': segment_end_lat,
                'lookahead_lon': segment_end_lon,
                'lookahead_dist': d,
                'segment_remaining': 0.0,
            }

        # Tekne'nin segment başlangıcına göre yerel konumu (m, ENU)
        cx = (current_lon - segment_start_lon) * cos_lat * 111000.0
        cy = (current_lat - segment_start_lat) * 111000.0

        # Segment üzerine skaler projeksiyon (0 = start, seg_len = end)
        proj = (cx * sx + cy * sy) / seg_len
        proj = max(0.0, min(seg_len, proj))  # segment içinde clamp

        # Cross-track: çapraz çarpım / seg_len (+ = sol, - = sağ)
        cross_track = (cx * sy - cy * sx) / seg_len

        # Lookahead mesafesi (hız oranlı, sabitler arası clamp)
        ld = max(self.LD_MIN, min(self.LD_MAX, self.K_LD * speed_norm))

        # Lookahead noktası: segment üzerinde "proj + ld" konumunda
        target_proj = min(seg_len, proj + ld)
        ratio = target_proj / seg_len
        lx_local = ratio * sx
        ly_local = ratio * sy

        # ENU → GPS dönüşüm
        lookahead_lat = segment_start_lat + ly_local / 111000.0
        lookahead_lon = (segment_start_lon
                        + lx_local / (cos_lat * 111000.0))

        # Lookahead'e yön + mesafe
        target_bearing = gps_bearing(current_lat, current_lon,
                                      lookahead_lat, lookahead_lon)
        angle_error = normalize_angle(target_bearing - current_heading)
        ld_actual = gps_distance(current_lat, current_lon,
                                  lookahead_lat, lookahead_lon)

        seg_remaining = seg_len - proj

        self.last_lookahead = (lookahead_lat, lookahead_lon)
        self.last_ld = ld

        return {
            'angle_error': angle_error,
            'cross_track': cross_track,
            'lookahead_lat': lookahead_lat,
            'lookahead_lon': lookahead_lon,
            'lookahead_dist': ld_actual,
            'segment_remaining': seg_remaining,
        }
