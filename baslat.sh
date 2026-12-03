#!/bin/bash
# ============================================================
# baslat.sh — İDA eğitim simülasyonu (tek komut)
# ============================================================
#   ./baslat.sh p1                  Tam parkur: P1 başından başlar, P2'ye otomatik geçer
#   ./baslat.sh p2                  Sadece Parkur 2 (engelli koridor), GN4'ten başlar
#   ./baslat.sh dalgali             Parkur 2 + 6 m/s yan rüzgar
#   ./baslat.sh varyant <ad>        Parkur 2, sdf_varyantlar/<ad>.sdf dünyasında
#   ./baslat.sh <mod> manuel        Otonom YOK — W/A/S/D ile tekneyi sen sür
#   ./baslat.sh yardim              Bu yardım
#
# Kapatmak: bu terminalde Ctrl+C (sim, köprüler, kamera hepsi kapanır).

KOK="$(cd "$(dirname "$0")" && pwd)"
VRX_WS="$HOME/ida_vrx_ws"
MOD="${1:-yardim}"
SURUS="${2:-otonom}"

yardim() { sed -n '2,13p' "$0" | sed 's/^# \{0,1\}//'; exit 0; }

# --- Dünya + başlangıç noktası seçimi ---
DUNYA="$KOK/sydney_regatta_parkur_yeni.sdf"
P2_TEST=false
case "$MOD" in
    p1)       ;;   # varsayılan spawn = P1 başlangıcı
    p2)       P2_TEST=true ;;
    dalgali)  P2_TEST=true; DUNYA="$KOK/sydney_regatta_parkur_dalgali.sdf" ;;
    varyant)
        P2_TEST=true
        [ -z "$2" ] && { echo "Varyant adı ver. Mevcutlar:"; ls "$KOK/sdf_varyantlar/" | sed 's/\.sdf$//; s/^/  /'; exit 1; }
        DUNYA="$KOK/sdf_varyantlar/${2%.sdf}.sdf"
        SURUS="${3:-otonom}" ;;
    yardim|-h|--help|*) yardim ;;
esac
[ -f "$DUNYA" ] || { echo "❌ Dünya dosyası yok: $DUNYA"; exit 1; }
if $P2_TEST; then   # GN4 = Parkur 2 girişi, GN5'e bakar
    export IDA_SPAWN_X=-837.382 IDA_SPAWN_Y=370.028 IDA_SPAWN_YAW=-0.012
fi

# --- Ortam ---
[ -f "$VRX_WS/install/setup.bash" ] || { echo "❌ Önce kurulum: ./kurulum.sh"; exit 1; }
source /opt/ros/jazzy/setup.bash
source "$VRX_WS/install/setup.bash"
export ROS_DISABLE_SHM=1
if command -v nvidia-smi >/dev/null 2>&1; then   # NVIDIA varsa harici kartla çiz
    export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
fi
mkdir -p "$KOK/logs"
cd "$KOK"

PIDLER=()
temizle() {
    echo -e "\n🛑 Kapatılıyor..."
    pkill -INT -f "gorev1_otonom.py" 2>/dev/null   # önce otonom: log/MP4 düzgün kapansın
    for p in "${PIDLER[@]}"; do kill "$p" 2>/dev/null; done
    pkill -f "gz sim" 2>/dev/null; pkill -f parameter_bridge 2>/dev/null
    pkill -f rqt_image_view 2>/dev/null
    sleep 1
    pkill -9 -f "gz sim" 2>/dev/null
    exit 0
}
trap temizle INT TERM

echo "🌍 Dünya: $(basename "$DUNYA")   🚤 Mod: $MOD   🎮 Sürüş: $SURUS"
echo "=== 1/3 Gazebo açılıyor (ilk açılış internetten model indirir, 1-2 dk sürebilir) ==="
ros2 launch vrx_gz competition.launch.py world:="$DUNYA" urdf:="$KOK/my_wamv.urdf.xacro" \
    > "$KOK/logs/gazebo_son.log" 2>&1 &
PIDLER+=($!)

# VRX'in kendi köprüsünün yayınladığı IMU topic'i görünene kadar bekle
# (en fazla ~3 dk). NOT: navsat'ı BEKLEME — o topic'i aşağıdaki köprümüz açar.
GPS=/world/sydney_regatta/model/wamv/link/wamv/gps_wamv_link/sensor/navsat/navsat
HAZIR=/wamv/sensors/imu/imu/data
for i in $(seq 1 90); do
    ros2 topic list 2>/dev/null | grep -qx "$HAZIR" && break
    sleep 2
done
ros2 topic list 2>/dev/null | grep -qx "$HAZIR" || { echo "❌ Gazebo açılmadı — logs/gazebo_son.log'a bak"; temizle; }

echo "=== 2/3 Sensör/motor köprüleri + kamera penceresi ==="
ros2 run ros_gz_bridge parameter_bridge \
  $GPS@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat \
  /world/sydney_regatta/model/wamv/link/wamv/imu_wamv_link/sensor/imu_wamv_sensor/imu@sensor_msgs/msg/Imu[gz.msgs.IMU \
  /zed_camera/image@sensor_msgs/msg/Image[gz.msgs.Image \
  /zed_camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image \
  /wamv/thrusters/left/thrust@std_msgs/msg/Float64]gz.msgs.Double \
  /wamv/thrusters/right/thrust@std_msgs/msg/Float64]gz.msgs.Double \
  --ros-args -r /zed_camera/image:=/zed_camera/image_raw -r /zed_camera/depth_image:=/zed_camera/depth \
  > "$KOK/logs/kopru_son.log" 2>&1 &
PIDLER+=($!)
sleep 2
ros2 run rqt_image_view rqt_image_view /zed_camera/image_raw > /dev/null 2>&1 &
PIDLER+=($!)

# --- Manuel sürüş ---
if [ "$SURUS" = "manuel" ]; then
    echo "=== 3/3 MANUEL SÜRÜŞ — W/A/S/D (çıkış: Ctrl+C) ==="
    python3 "$KOK/wasd_kontrol.py"
    temizle
fi

# --- Otonom ---
echo "=== 3/3 Otonom algoritma başlıyor ==="
python3 gorev1_otonom.py --ros-args -p sim_mode:=true -p p2_test:=$P2_TEST \
    --params-file config/pid.yaml --params-file config/kamera.yaml \
    --params-file config/thrust_mapping.yaml --params-file config/mission.yaml \
    --params-file config/yolo.yaml 2>&1 | tee "$KOK/logs/otonom_son.log" &
PIDLER+=($!)

for i in $(seq 1 60); do
    grep -q "SAGLIK KONTROL TAMAM" "$KOK/logs/otonom_son.log" 2>/dev/null && break
    sleep 1
done
echo
read -r -p "▶▶  Hazır. Görevi başlatmak için ENTER'a bas (iptal: Ctrl+C) " _
ros2 topic pub --once /gorev_baslat std_msgs/Bool "data: true" > /dev/null
echo "🚀 Görev başladı — Gazebo penceresinden izle. Bitirmek: Ctrl+C"
wait
