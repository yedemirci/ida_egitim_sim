"""Pinhole projeksiyon — kamera piksel -> world GPS (KTR §3.2 common/).

Saf fonksiyon zinciri (state YOK). Eski yer: gorev1_otonom.py satir 1671-1714,
_project_buoy_to_world method'u. Buradan ozgur (sinif disindan) cagrilir.

Frame zinciri:
  1) Pixel    -> Optical (ROS standart: x=sag, y=asagi, z=ileri)
  2) Optical  -> base_link (optical_joint rpy=(-pi/2, 0, -pi/2))
  3) Camera pitch (+15 derece URDF) duzeltmesi
  4) Kamera-GPS forward ofseti (1.60 m, KTR §3.2.5)
  5) base_link -> world ENU (heading rotasyonu)
  6) world ENU metre -> GPS lat/lon delta
"""
import math


# ZED 2i HD720 + URDF sabitleri (KTR §3.2.1)
DEFAULT_HFOV_RAD = 1.91986        # 110 derece
DEFAULT_WIDTH    = 1280
DEFAULT_HEIGHT   = 720
DEFAULT_PITCH    = math.radians(15.0)   # URDF rpy +15 derece (kamera yukari bakiyor)
DEFAULT_CAM_FWD  = 1.60           # m, GPS antenden kamera odagina (KTR §3.2.5)


def pinhole_focal(hfov_rad=DEFAULT_HFOV_RAD, width=DEFAULT_WIDTH):
    """Pinhole odak uzunlugu (piksel)."""
    return (width / 2.0) / math.tan(hfov_rad / 2.0)


def project_buoy_to_world(
    dcx, dcy, depth,
    heading_at_t,
    current_lat, current_lon,
    width=DEFAULT_WIDTH,
    height=DEFAULT_HEIGHT,
    fx=None, fy=None,
    pitch=DEFAULT_PITCH,
    cam_forward=DEFAULT_CAM_FWD,
):
    """Pixel + depth -> world GPS (lat, lon).

    Args:
        dcx, dcy:     bbox merkez pikseli (sutun, satir)
        depth:        ZED stereo derinlik (metre)
        heading_at_t: frame zamanindaki ENU heading (radyan)
        current_lat:  bot anlik GPS enlem
        current_lon:  bot anlik GPS boylam
    Returns:
        (lat, lon)    dubanin tahmini GPS koordinati
    """
    if fx is None:
        fx = pinhole_focal(width=width)
    if fy is None:
        fy = fx  # square pixel varsayimi

    # 1) Pixel -> optical frame
    x_o = (dcx - width / 2.0) * depth / fx
    y_o = (dcy - height / 2.0) * depth / fy
    z_o = depth

    # 2 + 3) Optical -> base_link (pitch dahil)
    cp = math.cos(pitch)
    sp = math.sin(pitch)
    base_x = z_o * cp - y_o * sp   # forward (yatay duzleme indirgendi)
    base_y = -x_o                   # left pozitif

    # 4) GPS antenden duba'ya forward kaymasi
    body_x = base_x + cam_forward
    body_y = base_y

    # 5) base_link -> world ENU
    ch = math.cos(heading_at_t)
    sh = math.sin(heading_at_t)
    east  = body_x * ch - body_y * sh
    north = body_x * sh + body_y * ch

    # 6) world ENU metre -> GPS delta
    cos_lat = math.cos(math.radians(current_lat))
    lat = current_lat + north / 111000.0
    lon = current_lon + east / (111000.0 * cos_lat)
    return lat, lon
