#!/bin/bash
# ============================================================
# kurulum.sh — İDA eğitim simülasyonu TEK SEFERLİK kurulum
# ============================================================
# Gereken: Ubuntu 24.04 + internet. Süre: ~15-30 dk (çoğu indirme).
# Ne yapar:
#   1) ROS 2 Jazzy yoksa kurar (Gazebo Harmonic ros-jazzy-ros-gz ile gelir)
#   2) Gerekli ROS/apt paketlerini kurar
#   3) Python paketlerini kurar (ultralytics = YOLO, opencv)
#   4) Resmi VRX'i (sabit sürüm) ~/ida_vrx_ws içine indirir, İDA yamasını
#      uygular ve derler
# Tekrar çalıştırmak güvenlidir: yapılmış adımları atlar.
#
# Kullanım:   ./kurulum.sh

set -e
KOK="$(cd "$(dirname "$0")" && pwd)"
VRX_WS="$HOME/ida_vrx_ws"
VRX_COMMIT="7609d1bd"      # takımın çalışan sürümü — DEĞİŞTİRME

yesil() { echo -e "\n\033[1;32m=== $* ===\033[0m"; }
hata()  { echo -e "\n\033[1;31m❌ $*\033[0m"; exit 1; }

# ---------- 0. Ön kontrol ----------
. /etc/os-release
[ "$VERSION_ID" = "24.04" ] || hata "Ubuntu 24.04 gerekli (sende: $PRETTY_NAME)"

# ---------- 1. ROS 2 Jazzy ----------
if [ ! -f /opt/ros/jazzy/setup.bash ]; then
    yesil "1/4 ROS 2 Jazzy kuruluyor (birkaç dakika)"
    sudo apt update
    sudo apt install -y software-properties-common curl
    sudo add-apt-repository -y universe
    ROS_APT_VER=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F '"tag_name"' | awk -F\" '{print $4}')
    curl -L -o /tmp/ros2-apt-source.deb \
      "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_VER}/ros2-apt-source_${ROS_APT_VER}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
    sudo dpkg -i /tmp/ros2-apt-source.deb
    sudo apt update
    sudo apt install -y ros-jazzy-desktop
else
    yesil "1/4 ROS 2 Jazzy zaten kurulu — atlandı"
fi

# ---------- 2. ROS/apt paketleri ----------
yesil "2/4 Gerekli paketler"
PAKETLER="ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-cv-bridge
    ros-jazzy-rqt-image-view ros-jazzy-launch-ros
    ros-jazzy-tf2-ros ros-jazzy-ros-gz-interfaces
    python3-colcon-common-extensions python3-pip git ffmpeg"
EKSIK=""
for p in $PAKETLER; do
    dpkg -s "$p" >/dev/null 2>&1 || EKSIK="$EKSIK $p"
done
if [ -n "$EKSIK" ]; then
    echo "Kurulacak:$EKSIK"
    sudo apt install -y $EKSIK
else
    echo "Hepsi zaten kurulu — atlandı"
fi

# ---------- 3. Python paketleri ----------
yesil "3/4 Python paketleri (YOLO ilk kurulumda ~3 GB indirir)"
# SÜRÜMLER SABİT: takımın çalışan makinesindeki set. numpy<2 ŞART — Ubuntu
# 24.04'teki ROS cv_bridge numpy 1.x'e göre derlenmiş; numpy 2 ile kamera
# görüntüsü dönüştürülemez (kurulum "tamam" der ama algoritma çalışmaz).
pip3 install --user --break-system-packages \
    "numpy<2" "ultralytics==8.4.47" "torch==2.11.0" "torchvision==0.26.0"
# Doğrulama: ROS cv_bridge + numpy + YOLO birlikte açılabiliyor mu
set +e
source /opt/ros/jazzy/setup.bash
set -e
python3 -c "
import numpy as np
from cv_bridge import CvBridge
CvBridge().cv2_to_imgmsg(np.zeros((2, 2, 3), dtype=np.uint8), 'bgr8')
import ultralytics
print('Python kontrol OK: numpy', np.__version__, '| ultralytics', ultralytics.__version__)
" || hata "Python paket kontrolü başarısız — çıktıyı takım lideriyle paylaş"

# ---------- 4. VRX (resmi, sabit sürüm) + İDA yaması ----------
yesil "4/4 VRX indiriliyor ve derleniyor (~5-10 dk)"
mkdir -p "$VRX_WS/src"
if [ ! -d "$VRX_WS/src/vrx/.git" ]; then
    git clone https://github.com/osrf/vrx.git "$VRX_WS/src/vrx"
fi
git -C "$VRX_WS/src/vrx" fetch -q origin
git -C "$VRX_WS/src/vrx" checkout -q -f "$VRX_COMMIT"
cp "$KOK/vrx_yama/competition.launch.py" "$VRX_WS/src/vrx/vrx_gz/launch/competition.launch.py"

set +e
source /opt/ros/jazzy/setup.bash
set -e
( cd "$VRX_WS" && colcon build --merge-install ) || hata "VRX derlemesi başarısız — yukarıdaki ilk 'error' satırını takım lideriyle paylaş"

yesil "KURULUM TAMAM ✅"
echo "Başlatmak için:   ./baslat.sh p1      (veya: ./baslat.sh yardim)"
