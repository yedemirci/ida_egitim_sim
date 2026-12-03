"""Derinlik (ZED depth) ortalama + kalite filtresi (KTR §3.2.2 + §5.4.1).

5x5 (varsayilan) grid sample, NaN/Inf temizle, median + spread + MAD hesap
döndurur. K4 gating (Plan §9): valid_count >= 12, spread < 0.8m, MAD < 0.3m
(esikler caller tarafindan kontrol edilir).

Eski yer: gorev1_otonom.py camera_callback icindeki 5x5 grid loop.
"""
import math


def derinlik_analiz(depth_image, cx, cy, grid_size=5,
                    min_dist=0.5, max_dist=30.0):
    """ZED depth_image'tan (cx, cy) etrafinda grid_size x grid_size pencere
    al, NaN/Inf temizle, istatistik dondur.

    Args:
        depth_image: 2D float ndarray (metre cinsinden) — None ise
                     bos sonuc doner
        cx, cy: piksel merkez (int)
        grid_size: tek sayi (5 = 5x5 = 25 piksel)
        min_dist/max_dist: median bu aralikta degilse real_distance None doner

    Returns:
        dict {
            'real_distance' : median (m) veya None
            'valid_count'   : int (NaN/Inf disindaki piksel sayisi, max grid^2)
            'spread'        : max - min (m) veya None
            'mad'           : median absolute deviation (m) veya None
        }
    """
    result = {
        'real_distance': None,
        'valid_count': 0,
        'spread': None,
        'mad': None,
    }
    if depth_image is None:
        return result

    hh, ww = depth_image.shape[:2]
    half = grid_size // 2
    values = []
    try:
        for gy in range(-half, half + 1):
            for gx in range(-half, half + 1):
                py, px = cy + gy, cx + gx
                if 0 <= py < hh and 0 <= px < ww:
                    v = depth_image[py, px]
                    if not math.isnan(v) and not math.isinf(v):
                        values.append(float(v))
    except (IndexError, ValueError):
        return result

    result['valid_count'] = len(values)
    if not values:
        return result

    values.sort()
    median = values[len(values) // 2]
    result['spread'] = values[-1] - values[0]
    # MAD: median of |v - median|
    abs_dev = sorted(abs(v - median) for v in values)
    result['mad'] = abs_dev[len(abs_dev) // 2]
    if min_dist < median < max_dist:
        result['real_distance'] = median
    return result
