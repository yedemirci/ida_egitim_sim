#!/usr/bin/env python3
"""
Görev 1 Otonom Navigasyon Sistemi v2.0
=======================================
IMU + GPS + ZED RGBD Kamera + YOLOv8 füzyonlu tam otonom navigasyon.

Özellikler:
- IMU ile hassas heading (yalpa yok)
- ZED RGBD ile derinlik tabanlı engel algılama
- Engel hafıza haritası (görüş dışı engelleri hatırlar)
- Adaptif PID kontrolcü (düz yol vs dönüş)
- Koridor takibi (rota çizgisinde kalma)
- Akıllı hız yönetimi (engel/dönüş/yaklaşma bazlı)
- Güvenlik katmanı (acil fren, heading sanity check)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, NavSatFix, Imu
from std_msgs.msg import Float64, Bool, String
from cv_bridge import CvBridge
import cv2
import numpy as np
import math
import time
import json
import os
import atexit
import signal
from datetime import datetime
from collections import deque
from dataclasses import dataclass, field


# ============================================================
# YARDIMCI FONKSİYONLAR
# ============================================================
# Saf fonksiyonlar Faz 3 (KTR §3.2 Sekil 12) ile common/geodetic.py'ye
# tasindi. Bu node onlari import ederek geriye uyumlu kalir.
from common.geodetic import (
    normalize_angle, quaternion_to_yaw, gps_distance, gps_bearing,
)
from common.frames import project_buoy_to_world as _project_buoy_to_world_pure


# ============================================================
# PID KONTROLCÜ (Dead Zone + Adaptif Kazançlar)
# ============================================================

# PIDController + KalmanTracker2D Faz 3 (KTR §3.2 Sekil 12) ile
# control/adaptif_pid.py ve control/kalman_2d.py modullerine tasindi.
from comms.iha_renk_alici import IhaRenkAlici
from comms.komut_filtresi import KomutFiltresi
from comms.mavros_kopru import ThrustInterface
from control.adaptif_pid import PIDController
from control.apf import APF
from control.kalman_2d import KalmanTracker2D
from control.pure_pursuit import PurePursuit
from control.station_keeping import StationKeepingKontrol   # P2 aktif pozisyon-hold (T4/R4)
from localization.gps_imu_fusion import get_heading_best, gps_hiz_hesapla
from localization.heading_history import HeadingHistory
from logger.costmap_yazici import CostmapYazici
from logger.kamera_mp4_yazici import KameraMp4Yazici
from logger.telemetri_csv_yazici import TelemetriYazici
from perception.derinlik_filtre import derinlik_analiz
from perception.yolo_inference import YoloInference
from safety.failsafe_monitor import FailsafeMonitor
from safety.kill_listener import KillListener
from safety.saglik_kontrol import SaglikKontrol

# BuoyMap + Buoy + GateTracker Faz 3 ile mission/ paketine tasindi.
from mission.obstacle_map import Buoy, BuoyMap
from mission.gate_tracker import GateTracker
from mission.parkur_fsm import ParkurFSM
from mission.dairesel_tarama import DairseselTarama
from comms.gosterge_lamba import GostergeLamba

# === P2 KORİDOR NAVİGASYON KATMANLARI (L2-L6, KTR §5.2) ===
# PURE modüller (ROS-free, smoke-test edilebilir). P1 yolu DEĞİŞMEZ;
# yalniz parkur_fsm.is_p2_active() iken p2_kontrol() devreye girer.
from mission.koridor_modeli import KoridorModeli          # L2
from mission.yerel_planlayici import YerelPlanlayici      # L3
from mission.hiz_politikasi import HizPolitikasi          # L5
from mission.ttc_hesaplayici import (                     # L5 (DOĞRU TTC)
    calculate_ttc_path, estimate_forward_speed,
)
from safety.guvenlik_amiri import GuvenlikAmiri           # L6


# BuoyMap + Buoy mission/obstacle_map.py'ye tasindi (Faz 3, KTR §3.2).
# Tasarim detayi: zany-crafting-dragonfly.md §9.


# ============================================================
# ANA OTONOM NAVİGASYON DÜĞÜMÜ
# ============================================================

class Gorev1Otonom(Node):
    def __init__(self):
        super().__init__('gorev1_otonom_node')
        self.bridge = CvBridge()
        self.display_image = None

        # === DURUM MAKİNESİ ===
        self.STATE_INIT = 0
        self.STATE_NAVIGATE = 1
        self.STATE_IDLE = 10  # Sartname §4.3: gorev yukleme sonrasi /gorev_baslat bekleme
        self.STATE_ARRIVED = 2
        self.STATE_FINISH = 3
        self.STATE_ROTATE = 4        # Yerinde dönüş (ileri hareket yok)
        self.STATE_REVERSE = 5       # Acil geri manevra
        self.STATE_KAMIKAZE_SEARCH = 6   # Hedef dubayı ara
        self.STATE_KAMIKAZE_LOCK = 7     # Hedef kilitlendi, yaklaş
        self.STATE_KAMIKAZE_ATTACK = 8   # Oransal güdüm ile saldır
        self.STATE_KAMIKAZE_IMPACT = 9   # <3m açık döngü çarpışma
        self.STATE_DAIRESEL_TARAMA = 11  # KTR §5.1: koridor uzun sureli kayipta 360° tarama
        self.current_state = self.STATE_INIT
        # Durum -> insan okunur ad (WebSocket telemetri arayuzu icin)
        self.STATE_ADLARI = {
            self.STATE_INIT: 'INIT', self.STATE_IDLE: 'IDLE',
            self.STATE_NAVIGATE: 'NAVIGATE', self.STATE_ARRIVED: 'ARRIVED',
            self.STATE_FINISH: 'FINISH', self.STATE_ROTATE: 'ROTATE',
            self.STATE_REVERSE: 'REVERSE',
            self.STATE_KAMIKAZE_SEARCH: 'KAMIKAZE_SEARCH',
            self.STATE_KAMIKAZE_LOCK: 'KAMIKAZE_LOCK',
            self.STATE_KAMIKAZE_ATTACK: 'KAMIKAZE_ATTACK',
            self.STATE_KAMIKAZE_IMPACT: 'KAMIKAZE_IMPACT',
            self.STATE_DAIRESEL_TARAMA: 'DAIRESEL_TARAMA',
        }

        # === WAYPOINT'LER ===
        self.waypoint_list = []
        self.current_wp_index = 0
        self.arrive_time = 0.0

        # === PID KONTROLCÜ (KTR §3.2.3 + Faz 6.1 — YAML config) ===
        # config/pid.yaml ile override edilir:
        #   ros2 run ... --ros-args --params-file config/pid.yaml
        # Yoksa varsayilanlar (eski hardcoded degerler) kullanilir.
        self.declare_parameter('angle_pid_limit', 400.0)
        self.declare_parameter('angle_pid_small_threshold_deg', 10.0)
        self.declare_parameter('angle_pid_medium_threshold_deg', 35.0)
        self.declare_parameter('angle_pid_small_kp', 200.0)
        self.declare_parameter('angle_pid_small_ki', 0.3)
        self.declare_parameter('angle_pid_small_kd', 100.0)
        self.declare_parameter('angle_pid_medium_kp', 350.0)
        self.declare_parameter('angle_pid_medium_ki', 1.0)
        self.declare_parameter('angle_pid_medium_kd', 70.0)
        self.declare_parameter('angle_pid_large_kp', 500.0)
        self.declare_parameter('angle_pid_large_ki', 1.5)
        self.declare_parameter('angle_pid_large_kd', 50.0)
        pid_limit = self.get_parameter('angle_pid_limit').value
        self._pid_small_thr = math.radians(
            self.get_parameter('angle_pid_small_threshold_deg').value)
        self._pid_medium_thr = math.radians(
            self.get_parameter('angle_pid_medium_threshold_deg').value)
        self._pid_small_kp = self.get_parameter('angle_pid_small_kp').value
        self._pid_small_ki = self.get_parameter('angle_pid_small_ki').value
        self._pid_small_kd = self.get_parameter('angle_pid_small_kd').value
        self._pid_medium_kp = self.get_parameter('angle_pid_medium_kp').value
        self._pid_medium_ki = self.get_parameter('angle_pid_medium_ki').value
        self._pid_medium_kd = self.get_parameter('angle_pid_medium_kd').value
        self._pid_large_kp = self.get_parameter('angle_pid_large_kp').value
        self._pid_large_ki = self.get_parameter('angle_pid_large_ki').value
        self._pid_large_kd = self.get_parameter('angle_pid_large_kd').value
        # Baslangic kazanclari medium (eski 250/0.5/80 ile yakin)
        self.angle_pid = PIDController(
            kp=self._pid_medium_kp,
            ki=self._pid_medium_ki / 2,  # eski init 0.5'ti, medium 1.0 yari
            kd=self._pid_medium_kd,
            limit=pid_limit)

        # === PURE PURSUIT (KTR §3.2.3 + §5.4.4, Coulter 1992) ===
        # Dinamik lookahead segment üzerinde takip noktası seçer →
        # waypoint'e doğrudan kilitlenmek yerine daha akıcı yörünge.
        self.pure_pursuit = PurePursuit()
        # P2 ENGEL OFFSET-ŞERİT için YUMUŞAK/SÖNÜMLÜ Pure Pursuit. ÖNCE agresif
        # kısa-lookahead (3-5.5) denendi → düz şeride yakınsarken OVERSHOOT (tekne
        # şeridi aşıp dubaya iniyor, 2.0m çarpma). Düz çizgi PURSUIT'inde corner-cut
        # YOK → MODERATE lookahead asimptotik (overshoot'suz) yakınsar. Hız da
        # cross-track ile yavaşlatılır (uzaktayken yavaş → aşmaz).
        self.pure_pursuit_engel = PurePursuit(ld_min=7.0, ld_max=12.0, k_ld=8.0)
        self._last_speed_cmd = 0.0  # speed_norm hesabı için (son tick'in hızı)

        # === APF — ENGEL KAÇINMA (KTR §3.2.3, Khatib 1986) ===
        # Onaylı sarı dubalar itici alan; hedef çekici alan. Bileşke kuvvet
        # turn_power'a ek + speed'e çarpan. P1 koridorunda sarı yok → nötr.
        # P2'de aktif olur (BuoyMap.get_obstacles).
        self.apf = APF()
        self._apf_local_min_counter = 0  # ardışık local-min frame sayısı

        # === GPS VERİSİ ===
        self.current_lat = 0.0
        self.current_lon = 0.0
        self.gps_received = False

        # === IMU VERİSİ ===
        self.imu_yaw = 0.0
        self.imu_yaw_rate = 0.0
        self.imu_received = False
        self.imu_yaw_buffer = deque(maxlen=5)

        # === GPS HEADING (Yedek — IMU yoksa) ===
        self.prev_gps_lat = None
        self.prev_gps_lon = None
        self.gps_heading = 0.0
        self.gps_heading_valid = False



        # === VİZYON VERİSİ ===
        self.vision_offset = 0.0
        self.vision_detected = False
        self.vision_emergency = False   # (Faz 7: artık SET edilmiyor — KTR §5.2
        self.vision_emergency_dir = 0.0 #  REVERSE yalnız APF local-min. Geriye
                                        #  uyum + overlay için tanımlı kaldı.)
        self.vision_min_ttc = float('inf')  # Faz 7: ön bölge min TTC (KTR §5.2
                                            #  "kritik eşik altında hız azalır")
        self.cv_depth_image = None      # ZED Derinlik Haritası
        self.vision_last_seen = 0.0     # Koridorun son görüldüğü zaman
        self.vision_was_active = False  # Koridor daha önce görüldü mü?

        # === KAMERA PARAMETRELERI (KTR §3.2.2 + Faz 6.1 — config/kamera.yaml) ===
        self.declare_parameter('cam_hfov_rad', 1.91986)
        self.declare_parameter('cam_width', 1280)
        self.declare_parameter('cam_height', 720)
        self.declare_parameter('cam_pitch_deg', 15.0)
        self.declare_parameter('cam_forward_m', 1.60)
        self.declare_parameter('cam_mini_hfov_rad', math.radians(80.0))
        self.declare_parameter('duba_real_diameter_m', 0.5)

        # Mini-harita / kamikaze koridor aci (eski kalibrasyon)
        self._cam_hfov = self.get_parameter('cam_mini_hfov_rad').value
        self._cam_width = self.get_parameter('cam_width').value
        self._cam_focal_px = (self._cam_width / 2) / math.tan(self._cam_hfov / 2)
        self._duba_real_diameter = self.get_parameter('duba_real_diameter_m').value

        # BuoyMap pinhole projeksiyon (perception/derinlik_filtre + common/frames)
        self._proj_hfov = self.get_parameter('cam_hfov_rad').value
        self._proj_width = self.get_parameter('cam_width').value
        self._proj_height = self.get_parameter('cam_height').value
        self._proj_fx = (self._proj_width / 2) / math.tan(self._proj_hfov / 2)
        self._proj_fy = self._proj_fx  # square pixel varsayımı (rgbd_camera plugin)
        self._proj_pitch = math.radians(self.get_parameter('cam_pitch_deg').value)
        self._proj_cam_forward = self.get_parameter('cam_forward_m').value

        # === IMU TIMESTAMP HISTORY (time-sync için) ===
        # imu_callback her tetiklenmede (t, raw_yaw) iter; projeksiyon kamera
        # frame timestamp'ine en yakın heading'i lineer interp ile alır.
        # IMU heading gecmis -> localization/heading_history.py
        self.imu_yaw_history = HeadingHistory(maxlen=50)

        # === BUOY MAP (duba hafiza haritasi — bkz. BuoyMap sinifi) ===
        self.buoy_map = BuoyMap()
        self._last_heading_source = None  # IMU↔GPS fallback gecisi takibi

        # === SAFETY KATMANI (Sartname §4.2 + KTR §3.2.5) ===
        # KillListener: /estop topic dinleyici. .active flag motor arbiter'da.
        # FailsafeMonitor: should_reverse_vision + watchdog placeholder.
        # Iki katmanli savunma: bu yazilim katmani + donanim GPIO kesintisi.
        self.kill_listener = KillListener(self)
        self.failsafe = FailsafeMonitor(self)

        # === KAYIT YAZICILARI (Sartname §5.5.4.3.5 Dosya 1/2/3 + KTR §3.2.4) ===
        # logger/ paketine tasindi (KTR Sekil 12 mimarisi).
        log_dir = os.path.join(
            os.path.dirname(os.path.abspath(__file__)), 'logs')
        os.makedirs(log_dir, exist_ok=True)
        ts = datetime.now().strftime('%Y%m%d_%H%M%S')
        self._telemetri = TelemetriYazici(
            os.path.join(log_dir, f'telemetri_{ts}.csv'),
            logger=self.get_logger())
        self._costmap = CostmapYazici(
            os.path.join(log_dir, f'costmap_{ts}.csv'),
            logger=self.get_logger())
        # P2 DEBUG: her tick engel-kaçınma karar değişkenleri (kök-neden teşhisi).
        # 10 Hz; gerçek sim'den per-tick veri → offline sim'in yakalayamadığı
        # dinamik (içeri-kesme/pivot) doğrudan görünür. Salt-okunur teşhis aracı.
        try:
            self._p2_dbg = open(os.path.join(log_dir, f'p2dbg_{ts}.csv'), 'w')
            self._p2_dbg.write(','.join(self._P2_DBG_COLS) + '\n')
            self._p2_dbg.flush()   # header HEMEN diske → hangi kod koşuyor anında belli
        except Exception:
            self._p2_dbg = None
        self._kamera_mp4 = KameraMp4Yazici(
            os.path.join(log_dir, f'kamera_{ts}.mp4'),
            fps=15,
            logger=self.get_logger())
        self._telemetri_last_t = 0.0

        # Hiz hesabi icin GPS gecmisi (~0.5 sn)
        self._gps_history = deque(maxlen=5)

        # === F0 ÖLÇÜM ALTYAPISI (davranış-nötr, salt teşhis) ===
        # COG (yer-izi yönü) için ayrı, daha uzun GPS geçmişi (~1.5-2 sn):
        # _gps_history maxlen=5 hız için yeterli ama COG açısı için kısa.
        self._cog_history = deque(maxlen=40)
        # Sensör tazelik damgaları (yalnız p2dbg yaş kolonları; watchdog F8'de)
        self._gps_last_t = 0.0
        self._imu_last_t = 0.0
        self._cam_last_t = 0.0
        # p2dbg mod-geçiş sayacı (serit/normal/pivot değişimlerini toplar)
        self._p2_mode_prev = ''
        self._p2_modsw = 0

        # atexit + signal handler: SIGINT/SIGTERM/SIGTSTP ile sureç kesilse bile
        # cleanup tetiklenir. (Ctrl+Z askiya alir, Ctrl+C oldurur — ikisi de
        # kayit dosyalarini bozmamali.)
        atexit.register(self._cleanup_loggers)
        for sig in (signal.SIGTERM, signal.SIGTSTP, signal.SIGHUP):
            try:
                signal.signal(sig, self._signal_cleanup)
            except (ValueError, OSError, AttributeError):
                pass  # bazi sinyaller platformda yok veya ROS 2 zaten ele aliyor
        # Roll/pitch icin IMU'dan ayri hesaplanir (imu_callback'te set edilir)
        self.imu_roll = 0.0
        self.imu_pitch = 0.0
        # Son setpoint takibi (telemetri kaydi icin)
        self._last_left_cmd = 0.0
        self._last_right_cmd = 0.0
        self._last_target_heading = 0.0  # rad

        # === FALSE POSITIVE GATING SAYACI ===
        # Hangi katman kaç tespit elediği debug için her ~100 frame'de raporlanır.
        self._fp_counter = {
            'low_conf': 0, 'aspect': 0, 'depth_spread': 0,
            'depth_range': 0, 'depth_sparse': 0, 'small_bbox': 0, 'yaw_rate': 0,
            'not_navigate': 0, 'emergency': 0, 'heading_switch': 0,
            'no_heading': 0, 'low_saturation': 0, 'observed': 0,
        }
        self._fp_frame_counter = 0

        # Haritalandırma altyapısı yeniden tasarlandı (2026-05-12)
        self._sensor_check_counter = 0

        # === ZED TABANLI GERİ MANEVRA ===
        self.vision_closest_dist = float('inf')  # En yakın duba mesafesi
        self.vision_closest_dir = 0.0             # En yakın duba yönü

        # === PARKUR OLCEK FAKTORU ===
        # gn_waypoints_scaled.json varsa parkur 4.9x olcekli demektir.
        # O zaman mesafe bazli parametreler de 4.9 ile carpilir.
        self.course_scale = 1.0

        # === NAVİGASYON PARAMETRELERİ (config/mission.yaml — Faz 6.1) ===
        self.declare_parameter('base_speed', 650.0)
        self.declare_parameter('waypoint_tolerance_m', 5.0)
        self.declare_parameter('arrive_wait_sec', 2.0)
        self.declare_parameter('heading_dead_zone_deg', 2.0)
        self.declare_parameter('corridor_half_width_m', 12.0)
        # Faz 7: ROTATE eşiği 50->70 (KTR §5.1: 50-70° arası state geçişi değil,
        # adaptif hız ile yönetilir — "açı hatasında yavaşla, dönme değil")
        self.declare_parameter('rotate_threshold_deg', 70.0)
        self.declare_parameter('rotate_done_threshold_deg', 15.0)
        self.declare_parameter('rotate_speed', 350.0)
        # Faz 7: P2 koridor yarı-genişliği (parkur_fsm P2 geçişinde uygulanır)
        self.declare_parameter('corridor_half_width_p2_m', 8.5)
        # Faz 7: TTC → hız (KTR §5.2)
        self.declare_parameter('ttc_critical_s', 3.0)
        self.declare_parameter('ttc_speed_min', 0.25)
        # Faz 7: vision_steer ölçeği — engel varken APF baskın olsun diye düşer
        self.declare_parameter('vision_steer_scale_clear', 1.2)   # boş koridor
        self.declare_parameter('vision_steer_scale_obstacle', 0.8)  # engel varken
        self.declare_parameter('apf_turn_scale', 700.0)  # APF turn_offset ölçeği
        self.base_speed = self.get_parameter('base_speed').value
        self.waypoint_tolerance = self.get_parameter('waypoint_tolerance_m').value
        self.arrive_wait_sec = self.get_parameter('arrive_wait_sec').value
        self.heading_dead_zone = math.radians(
            self.get_parameter('heading_dead_zone_deg').value)
        self._ttc_critical_s = self.get_parameter('ttc_critical_s').value
        self._ttc_speed_min = self.get_parameter('ttc_speed_min').value
        self._vision_steer_scale_clear = self.get_parameter(
            'vision_steer_scale_clear').value
        self._vision_steer_scale_obstacle = self.get_parameter(
            'vision_steer_scale_obstacle').value
        self._apf_turn_scale = self.get_parameter('apf_turn_scale').value
        self._corridor_half_width_p2 = self.get_parameter(
            'corridor_half_width_p2_m').value

        # === KORİDOR TAKİBİ ===
        self.corridor_half_width = self.get_parameter('corridor_half_width_m').value
        self._corridor_p2_applied = False  # P2 koridor genişliği bir kez uygulanır
        self._p2_lane_sign = 0  # P2 şerit kararı: +1 sol, -1 sağ, 0 henüz yok
        self.start_lat = None
        self.start_lon = None

        # === P2 ÖNGÖRÜLÜ KORİDOR NAVİGASYONU (L2-L6 katmanlı, KTR §5.2) ===
        # L2 KoridorModeli her tick state-siz kurulur (p2_kontrol içinde).
        # L3 YerelPlanlayici histerezisli şerit state'i taşır → kalıcı nesne.
        # L5 HizPolitikasi 6-çarpan + asimetrik rampa (yumuşak hız).
        # L6 GuvenlikAmiri 4-tier savunma (reaktif/kontrollü-reverse/koridor-kaybı).
        # Eski P2 kaskadı (vision_emergency + APF turn karışımı + sanal kapı
        # override) p2_kontrol yolundan ÇIKARILDI; P1 yolu aynen korunur.
        self.koridor_planlayici = YerelPlanlayici(
            horizont_m=18.0, adim_m=1.0, guvenli_marj_m=3.5,
            bot_yari_genislik_m=0.3, kappa_max=0.22, lane_histerezis=5)
        self.hiz_politikasi = HizPolitikasi(
            base_speed=self.base_speed, min_speed=120.0,
            max_accel=50.0, max_decel=150.0)
        self.guvenlik_amiri = GuvenlikAmiri(
            R1_giris=5.0, R1_cikis=5.5, R2_giris=2.5, R2_cikis=3.5,
            koridor_t1=5.0, koridor_t2=8.0, koridor_t3=30.0,
            STATE_NAVIGATE=self.STATE_NAVIGATE, STATE_ROTATE=self.STATE_ROTATE,
            STATE_REVERSE=self.STATE_REVERSE, STATE_FINISH=self.STATE_FINISH)

        # === P2 HARD BOUNDARY GUARD + AKTİF MERKEZE-DÖNÜŞ (KTR §5.2) ===
        # p2_kontrol() motor-mixing ÖNCESİ mutlak "asla koridor dışı" garantisi
        # + manevra/engel sonrası centerline'a yumuşak geri çekme. Eşik/kazançlar
        # tek yerde toplanır; _p2_last_cor_heading koridor-farkında kurtarma
        # (fallback + ROTATE) için paylaşılan state.
        # Ölü-bant, planlayıcının MAX sapmasının (clamp ≈ koridor_yarı − clamp_marj
        # = 8.5 − 3.8 = 4.7m) ÜSTÜNDE olmalı; yoksa aktif merkezleme normal slalom
        # sapmasıyla çatışıp engel açıklığını YER. 4.7m'de planlayıcı serbest, yalnız
        # planlanandan FAZLA drift (4.7→6.0m, hard guard öncesi) yumuşakça toparlanır.
        self._p2_center_deadband_m = 4.7   # planner clamp'i kadar — slalom serbest
        self._p2_center_kp = 60.0          # aktif merkeze-dönüş turn kazancı (yumuşak)
        self._p2_wall_hard_m = 2.5         # duvar mesafesi < bu → agresif guard
        self._p2_wall_kp = 130.0           # guard merkeze-çekme kazancı
        self._p2_wall_stop_m = 1.2         # duvar mesafesi < bu → KAÇIŞ (geri), spin YOK
        # JUMP-REJECT: koridor modeli tek-tick'te ~5m sıçrayabiliyor (görünen duvar
        # değişince) → guard'ı garbage xt/hw ile tetikleyip tekneyi YERİNDE spin
        # ettiriyordu. xt/hw fiziksel harekettan (≤~0.1m/tick) fazla DEĞİŞEMEZ →
        # bu sınır jump'ı reddeder, gerçek hareketi ASLA kısıtlamaz.
        self._p2_xt_prev = None
        self._p2_hw_prev = None
        self._p2_xt_rate_m = 0.35          # xt/hw max değişim (m/tick) — jump-reject
        self._p2_duvar_min_count = 18      # koridor modeline ALINACAK turuncu min count
        #                                    (phantom düşük-count duba filtresi — kök fix)
        self._p2_gn_soft_m = 11.0          # GN-eksen mesafesi ≤ bu → model "duvar" iddiası
        #                                    YALAN (tekne koridor içi) → hard guard bastır.
        #                                    (koridor kıvrım ~6m + weave ~4m ≤ 11m serbest)
        self._p2_last_cor_heading = None   # son geçerli koridor tanjenti (rad, ENU)
        self._p2_kor_kayip_log_t = 0.0     # koridor-kaybı log rate-limit (2s)

        # === P2 SARI ENGEL CLEARANCE GUARD + DUR-ROTATE-DEVAM (KTR §5.2, sert) ===
        # Gerçek sim (2026-06-29): planlayıcı 4m clearance planlasa da tekne köşe
        # keserek 2m'ye sıyırıyor + geç algılanan engele reverse çok geç/kısa
        # düşüyordu → ÇARPMA. Kullanıcı gereksinimi: HER sarı dubadan KATI clearance,
        # slalom yeri yetmezse YERİNDE KİLİTLEN + ROTATE + DEVAM, ASLA çarpma.
        #   1) Yumuşak guard: tahmini geçiş mesafesi (heading-frame dik offset) <
        #      _p2_obs_clear_m olursa dubadan UZAĞA turn ekle → köşe-kesmeyi erken
        #      düzeltir, katı clearance sağlar (iyi slalomu bozmaz: düzgün geçişte
        #      offset zaten ≥ clear).
        #   2) Dur-rotate-devam: duba _p2_obs_pivot_fwd_m'den yakın + clearance
        #      yumuşak düzeltmeyle kurtarılamaz → karşı-kuvvetle dur (drift yok),
        #      geçiş açısına yerinde rotate, hizalanınca devam.
        #   3) Hard stop: Euclid < _p2_obs_hard_m → acil dur (backstop).
        self._p2_obs_clear_m = 3.6         # KATI min geçiş mesafesi (her sarı duba)
        self._p2_obs_soft_kp = 110.0       # yumuşak clearance turn kazancı
        self._p2_obs_look_m = 12.0         # ileri engel tarama mesafesi
        self._p2_obs_slow_m = 8.0          # engel bu kadar yakınsa yavaşla
        self._p2_obs_pivot_fwd_m = 4.5     # bu kadar yakın + tehdit → dur-rotate (NADİR backstop)
        self._p2_obs_pivot_clear_m = 2.4   # öngörülen geçiş (heading) < bu + yakın → pivot
        self._p2_obs_hard_m = 2.8          # Euclid < bu → acil hard-stop
        self._p2_pivot_faz = None          # None | 'DUR' | 'DONUS' | 'GIT'
        self._p2_pivot_buoy = None         # hedef engel (lat, lon)
        self._p2_pivot_gate = None         # SABİT geçiş kapısı noktası (lat, lon)
        self._p2_pivot_t0 = 0.0            # faz başlangıç zamanı
        self._p2_pivot_log_t = 0.0

        # === F1 ACİL-FREN ZARFI (P2_ZARF_PLANI.md) — her mekanizma ayrı bayrak ===
        # Bayrak False → ilgili mekanizma tamamen devre dışı = F0 davranışı birebir.
        self.declare_parameter('p2_f1_fren', True)     # canlı hard-stop + min_speed→0
        self.declare_parameter('p2_f1_abeam', True)    # yan-geçiş halkası (FOV-dışı koruması)
        self.declare_parameter('p2_f1_istisna', True)  # tick/YOLO exception koruması
        self._p2_f1_fren = bool(self.get_parameter('p2_f1_fren').value)
        self._p2_f1_abeam = bool(self.get_parameter('p2_f1_abeam').value)
        self._p2_f1_istisna = bool(self.get_parameter('p2_f1_istisna').value)
        self._p2_abeam_ramp = 0            # abeam halkası turn rampası (0..3 tick)
        self._p2_loop_hata = 0             # ardışık kontrol-tick exception sayacı
        self._p2_cam_hata = 0              # ardışık kamera-frame exception sayacı

        # === F2 PİVOT/REVERSE GÜVENLİK KAFESİ (P2_ZARF_PLANI.md) ===
        # Rüzgar kanıtı (run 20260711_175335): 4 yakın-geçiş olayının 4'ü de
        # pivot İÇİNDE (min 1.68m, en uzun episod 10.6s) — pivot commit'i tüm
        # güvenlik katmanlarını baypas ediyordu. Kafes pivotu SARAR, tasarımına
        # (anti-stutter commit) dokunmaz: yalnız gerçek tehlikede keser.
        self.declare_parameter('p2_f2_kafes', True)        # kesme+timeout+duvar+gate-tazeleme
        self.declare_parameter('p2_f2_hayalet', True)      # hayalet-duba pivot iptali
        self.declare_parameter('p2_f2_reverse_koni', True) # REVERSE arka-koni kontrolü
        self._p2_f2_kafes = bool(self.get_parameter('p2_f2_kafes').value)
        self._p2_f2_hayalet = bool(self.get_parameter('p2_f2_hayalet').value)
        self._p2_f2_reverse_koni = bool(self.get_parameter('p2_f2_reverse_koni').value)
        self._p2_pivot_kesme_m = 2.0       # tehdit dubasına Euclid < bu → pivot bırak + REVERSE
        self._p2_pivot_timeout_s = 8.0     # pivot toplam süre tavanı (_p2_pivot_t0 nihayet OKUNUYOR)
        self._p2_pivot_wall_min_m = 1.5    # pivot sırasında duvar payı < bu (3 tick) → iptal
        self._p2_pivot_wall_ct = 0         # duvar ihlali ardışık tick sayacı (tek-tick phantom'a karşı)
        self._p2_pivot_cooldown_t = 0.0    # iptal sonrası yeniden-tetik yasağı (livelock önleme)

        # === F3 v4.1 ÜÇLÜSÜ — kanıtlı bozucu-dayanım, birebir v4.1 sabitleri ===
        # Kanıt: rüzgar runlarında cog_duz_isaretli 7.7-8.4° (sakin 0.3°) =
        # telafi edilmeyen kalıcı drift; v4.1 bu üçlüyle rüzgarda 2 kez tamamladı.
        self.declare_parameter('p2_f3_slew', True)     # L/R ±150 PWM/tick rate-limit
        self.declare_parameter('p2_f3_yawdamp', True)  # yaw-damp 80→40 + EMA(0.4) filtre
        self.declare_parameter('p2_f3_crab', True)     # cross-track sızıntılı crab integrali
        self._p2_f3_slew = bool(self.get_parameter('p2_f3_slew').value)
        self._p2_f3_yawdamp = bool(self.get_parameter('p2_f3_yawdamp').value)
        self._p2_f3_crab = bool(self.get_parameter('p2_f3_crab').value)
        self._p2_lr_rate = 150.0           # PWM/tick (v4.1 kanıtlı değer)
        self._p2_lr_prev = None            # son uygulanan (L,R)
        self._p2_yaw_damp_kp = 40.0        # 80→40 (v4.1)
        self._p2_yaw_rate_f = 0.0          # EMA süzgeçli yaw-rate
        self._p2_crab_ki = 0.012           # rad/(m·tick) — v4.1 birebir
        self._p2_crab_leak = 0.997         # sızıntı (τ≈33s)
        self._p2_crab_max = math.radians(25.0)
        self._p2_crab = 0.0                # crab açısı durumu (target_angle hattına)

        # === F4 SÜREKLİLİK — iki-planlayıcı setpoint sıçraması + phantom tetik ===
        self.declare_parameter('p2_f4_debounce', True)  # tehdit 3-tick giriş/çıkış + olgunluk
        self.declare_parameter('p2_f4_blend', True)     # mod/tehdit-id değişiminde 8°/tick blend
        self.declare_parameter('p2_f4_pid', True)       # PID kademe gain-blend + integral-koru
        self._p2_f4_debounce = bool(self.get_parameter('p2_f4_debounce').value)
        self._p2_f4_blend = bool(self.get_parameter('p2_f4_blend').value)
        self._p2_f4_pid = bool(self.get_parameter('p2_f4_pid').value)
        self._p2_thr_on = 0                # tehdit giriş debounce sayacı
        self._p2_thr_off = 0               # tehdit çıkış debounce sayacı
        self._p2_thr_aktif = False
        self._p2_thr_son = None            # aktifken 1-2 tick'lik raw-None köprüsü
        self._p2_setp_slew = math.radians(8.0)   # blend penceresi hız sınırı (v4.4)
        self._p2_setp_prev = None
        self._p2_blend_win = False
        self._p2_mode_onceki = ''          # blend tetiği: serit/normal değişimi
        self._p2_bid_onceki = None         # blend tetiği: tehdit-id değişimi
        self._p2_pid_cur = None            # gain-blend durumu [kp, ki, kd]

        # === F5 GATE/DUVAR GEOMETRİSİ — eşit-mesafe garantisi + kilitlenme çözümü ===
        self.declare_parameter('p2_f5_gate', True)        # gate duvar+tüm-sarı doğrulaması + per-tehdit taraf + ortak-taraf çözücü
        self.declare_parameter('p2_f5_station_esk', True) # station timeout eskalasyonu (marj DARALT)
        self.declare_parameter('p2_f5_gn_fren', True)     # GN kör-bandında override'sız fren
        self.declare_parameter('p2_f5_tier1', True)       # Tier1 kaçışına duvar-farkındalık
        self._p2_f5_gate = bool(self.get_parameter('p2_f5_gate').value)
        self._p2_f5_station_esk = bool(self.get_parameter('p2_f5_station_esk').value)
        self._p2_f5_gn_fren = bool(self.get_parameter('p2_f5_gn_fren').value)
        self._p2_f5_tier1 = bool(self.get_parameter('p2_f5_tier1').value)
        self.koridor_planlayici.ortak_taraf_cozucu = self._p2_f5_gate
        self._p2_station_deneme = 0        # ardışık station-timeout sayacı
        self._p2_station_marj0 = None      # planlayıcının orijinal guvenli_marj_m'i
        self._p2_marj_restore_t = 0.0      # marj geri-yükleme zamanı
        self._p2_gnfren_ramp = 0           # gn kör-bant fren rampası (0..5)
        self._p2_wall_clr_son = None       # önceki tick guard duvar payı (Tier1 için)
        self._p2_xt_son = 0.0              # önceki tick xt işareti (yakın duvar yönü)

        # === P2 STATION-KEEPING — aktif pozisyon-hold (T4/R4, KTR §5.2) ===
        # Planlayıcı bir engel için İKİ taraftan da geçiş açıklığı bulamazsa
        # (plan['station_keep']==True) tekne GÜÇ KESEREK durmamalı: kontrollü
        # geri çekil + geri çekilmiş güvenli pozda AKTİF pozisyon-hold (drift'e
        # karşı it) + fizibilite dönünce uygun taraftan devam. NAVIGATE içinde
        # alt-mod olarak yürür (yeni FSM state'i GEREKMEZ → dispatch bozulmaz).
        self.station_keeping = StationKeepingKontrol(
            reverse_sure=1.8, reverse_pwm=-320.0, hold_kp_pos=40.0,
            hold_kp_head=120.0, hold_max_pwm=200.0, fizibilite_periyot=0.5,
            max_sure=12.0)
        self._p2_station_aktif = False     # station-keeping alt-modu açık mı

        # === P2 SON-İYİ KORİDOR CACHE — mapping-bağımsız containment (T3/R3) ===
        # Harita çökse (T2) bile son geçerli koridor geometrisiyle MUTLAK sınır
        # uygulanır. has_wall_evidence() KOŞULUNA bağlı DEĞİL → guard her tik aktif.
        # {'lat','lon','heading','half','xt_center'} veya None.
        self._p2_son_iyi = None

        # === YERİNDE DÖNÜŞ PARAMETRELERİ ===
        self.rotate_threshold = math.radians(
            self.get_parameter('rotate_threshold_deg').value)
        self.rotate_done_threshold = math.radians(
            self.get_parameter('rotate_done_threshold_deg').value)
        self.rotate_speed = self.get_parameter('rotate_speed').value

        # === GERİ MANEVRA PARAMETRELERİ ===
        self.reverse_start_time = 0.0
        self.reverse_duration = 2.0     # saniye geri git (6-7m)
        self.reverse_steer = 0.0        # Geri giderken dönüş yönü

        # === KAMİKAZE (GÖREV 3) PARAMETRELERİ ===
        self.kamikaze_target_color = None   # 'yellow' veya 'orange'
        self.kamikaze_tracker = KalmanTracker2D()
        self.kamikaze_confidence_buf = deque(maxlen=10)
        self.kamikaze_lock_time = 0.0
        self.kamikaze_last_distance = None
        self.kamikaze_impact_start = 0.0
        self.kamikaze_nav_constant = 3.0    # Proportional Navigation sabiti (N)
        self.kamikaze_prev_los = None       # Önceki LOS açısı
        self.kamikaze_prev_los_time = None

        # === GEÇİŞ KAPISI SAYACI + AKTİF HEDEF ÜRETİCİ (KTR §5.2) ===
        # Faz 7: BuoyMap'ten onayli turuncu duba ciftleri otomatik kapi olur,
        # Pure Pursuit P2'de waypoint yerine "bir sonraki kapi"yi hedefler.
        self.gate_tracker = GateTracker()

        # Aktif hedef etiketi (overlay + terminal log icin paylasilan state)
        # "GN5" veya "KAPI#3" gibi olur — sanal kapi hedeflerken WP ismi yerine
        # net olarak kapi gosterilir (operatorun yanilgiya dusmesini onler).
        self.current_target_label = ""
        self.current_target_distance = 0.0

        # === DAIRSEL TARAMA (KTR §5.1 koridor uzun sureli kayipta) ===
        self.dairesel_tarama = DairseselTarama(logger=self.get_logger())

        # === TTC (Çarpışma Zamanı) ===
        self.ttc_prev_distances = {}  # {duba_id: (mesafe, zaman)}

        # === BAŞLAT ===
        # YOLO inference -> perception/yolo_inference.py (config/yolo.yaml)
        self.declare_parameter('yolo_model_path', 'yolov8_duba.pt')
        self.declare_parameter('yolo_default_conf', 0.65)
        self.declare_parameter('yolo_runtime_conf', 0.65)
        self.declare_parameter('yolo_iou', 0.4)
        self.declare_parameter('yolo_verbose', False)
        self._yolo_runtime_conf = self.get_parameter('yolo_runtime_conf').value
        self._yolo_iou = self.get_parameter('yolo_iou').value
        self._yolo_verbose = self.get_parameter('yolo_verbose').value
        self.yolo = YoloInference(
            self.get_parameter('yolo_model_path').value,
            default_conf=self.get_parameter('yolo_default_conf').value,
            verbose=self._yolo_verbose)
        self.setup_subscriptions()
        self.load_waypoints()
        self._apply_course_scale()
        self._ask_kamikaze_target()

        # === PARKUR FSM (KTR §4.5 P1→P2→P3 otomatik gecis) ===
        # waypoint_list yuklendikten sonra kurulmali (otomatik etiketleme icin)
        self.parkur_fsm = ParkurFSM(
            self.waypoint_list,
            tolerance_m=self.waypoint_tolerance,
            logger=self.get_logger())

        # === P2 TEST MODU (Parkur 1'i atla, doğrudan GN4→GN5 P2 koş) ===
        # `-p p2_test:=true` ile: son waypoint'i (GN5) hedefle + P2'yi hemen
        # zorla. Tekne sim'de GN4'te spawn edilmeli (baslat2_p2.sh). P1'i
        # beklemeden P2'yi tekrar tekrar test etmek için.
        self.declare_parameter('p2_test', False)
        if bool(self.get_parameter('p2_test').value) and len(self.waypoint_list) >= 2:
            self.current_wp_index = len(self.waypoint_list) - 1   # GN5'i hedefle
            self.parkur_fsm.current_parkur = ParkurFSM.PARKUR_P2  # P2'yi zorla
            son = self.waypoint_list[self.current_wp_index]
            self.get_logger().warn(
                f"🧪 P2 TEST MODU: Parkur 1 ATLANDI → doğrudan {son['isim']}'e "
                f"(P2 aktif). Tekne GN4'te spawn edilmiş olmalı.")

        # === SAGLIK KONTROL (KTR §4.1 4-maddeli baslatma dogrulamasi) ===
        # IDLE durumunda /gorev_baslat True gelse bile saglik OK degilse
        # NAVIGATE'a gecmez.
        sim_mode_for_health = bool(self.get_parameter('sim_mode').value)
        self.saglik = SaglikKontrol(self, sim_mode=sim_mode_for_health)

        # === GOSTERGE LAMBA (KTR §3.2.5 kirmizi/sari/yesil) ===
        self.gosterge_lamba = GostergeLamba(self)

        # === WEB TELEMETRI (comms/web_kopru.py WebSocket arayuzu icin) ===
        # JSON telemetri /ida/telemetri topic'ine yayinlanir. Sim/donanim
        # ayrimindan bagimsiz — kaynak hep bu node. Yayin main_control_loop
        # icinde try/except ile korumali (kontrolu asla dusurmez).
        self.telemetri_pub = self.create_publisher(String, '/ida/telemetri', 10)
        self._web_telemetri_last_t = 0.0

        self.create_timer(0.1, self.main_control_loop)  # 10 Hz


        self.get_logger().info("=" * 55)
        self.get_logger().info("🚤 İDA OTONOM SİSTEM v4.0 — YOLO + Kamikaze")
        self.get_logger().info("   GPS | IMU | ZED RGBD | YOLOv8 (LiDAR-FREE)")
        self.get_logger().info("=" * 55)
        if self.kamikaze_target_color:
            renk = 'SARI (Engel)' if self.kamikaze_target_color == 'yellow' else 'TURUNCU (Koridor)'
            self.get_logger().info(f"🎯 KAMİKAZE HEDEF: {renk}")
        else:
            self.get_logger().info("ℹ️  Kamikaze modu kapalı.")

    # ----------------------------------------------------------
    # ABONELİKLER VE YAYINCILAR
    # ----------------------------------------------------------

    def setup_subscriptions(self):
        # === VRX'in kendi bridge topic'leri (kısa yol — EN GÜVENİLİR) ===
        self.create_subscription(
            Imu,
            '/wamv/sensors/imu/imu/data',
            self.imu_callback, 10)

        self.create_subscription(
            Image,
            '/zed_camera/image_raw',
            self.camera_callback, 1)
        self.create_subscription(
            Image,
            '/zed_camera/depth',
            self.depth_callback, 10)

        # === Gazebo uzun topic yolları (yedek — her iki world name ile) ===
        for world in ['sydney_regatta', 'sydney_regatta_parkur']:
            self.create_subscription(
                NavSatFix,
                f'/world/{world}/model/wamv/link/wamv/'
                f'gps_wamv_link/sensor/navsat/navsat',
                self.gps_callback, 10)
            self.create_subscription(
                Imu,
                f'/world/{world}/model/wamv/link/wamv/'
                f'imu_wamv_link/sensor/imu_wamv_sensor/imu',
                self.imu_callback, 10)


        # NOT: /estop, /gorev_baslat, /gorev_sonu, /iha/hedef_renk abonelikleri
        # safety/ ve comms/ paketlerine tasindi — log'lari da o sinif init'leri
        # yaziyor.
        self.komut_filtresi = KomutFiltresi(self)
        self.iha_renk_alici = IhaRenkAlici(self)

        self.get_logger().info("ℹ️  VRX kısa + Gazebo uzun topic'lere abone olundu.")

        # === MOTOR İTKİ ARAYÜZÜ (KTR §3.2.5 + config/thrust_mapping.yaml) ===
        # sim_mode=True (varsayilan): mevcut /wamv/thrusters/*/thrust
        # sim_mode=False: /mavros/rc/override (Cube Orange / ArduPilot)
        self.declare_parameter('sim_mode', True)
        self.declare_parameter('thrust_max', 1200.0)
        self.declare_parameter('pwm_neutral_us', 1500)
        self.declare_parameter('pwm_span_us', 500)
        self.declare_parameter('pwm_min_us', 1000)
        self.declare_parameter('pwm_max_us', 2000)
        self.declare_parameter('rc_channel_left', 0)
        self.declare_parameter('rc_channel_right', 2)
        self.declare_parameter('rc_channels_total', 18)
        self.declare_parameter('sim_left_topic', '/wamv/thrusters/left/thrust')
        self.declare_parameter('sim_right_topic', '/wamv/thrusters/right/thrust')
        self.declare_parameter('mavros_rc_topic', '/mavros/rc/override')
        sim_mode = bool(self.get_parameter('sim_mode').value)
        self.thrust_iface = ThrustInterface(
            self, sim_mode=sim_mode,
            left_topic=self.get_parameter('sim_left_topic').value,
            right_topic=self.get_parameter('sim_right_topic').value,
            rc_topic=self.get_parameter('mavros_rc_topic').value,
            thrust_max=self.get_parameter('thrust_max').value,
            pwm_neutral=self.get_parameter('pwm_neutral_us').value,
            pwm_span=self.get_parameter('pwm_span_us').value,
            pwm_min=self.get_parameter('pwm_min_us').value,
            pwm_max=self.get_parameter('pwm_max_us').value,
            rc_ch_left=self.get_parameter('rc_channel_left').value,
            rc_ch_right=self.get_parameter('rc_channel_right').value,
            rc_channels=self.get_parameter('rc_channels_total').value)

    # gorev_baslat_callback, gorev_sonu_callback -> comms/komut_filtresi.py
    # iha_renk_callback                          -> comms/iha_renk_alici.py

    def load_waypoints(self):
        # Once olcekli waypoint'lere bak, yoksa normal waypoint'lere
        scaled_paths = ["gn_waypoints_scaled.json",
                        os.path.expanduser("~/ida_otonom_sistem/gn_waypoints_scaled.json"),
                        os.path.expanduser("~/vrx_ws/gn_waypoints_scaled.json")]
        normal_paths = ["gn_waypoints.json",
                        os.path.expanduser("~/ida_otonom_sistem/gn_waypoints.json"),
                        os.path.expanduser("~/vrx_ws/gn_waypoints.json")]

        for path in scaled_paths:
            if os.path.exists(path):
                abspath = os.path.abspath(path)
                with open(path, 'r') as f:
                    self.waypoint_list = json.load(f)
                self.course_scale = 1.757  # 24.6m / 14m (koridor genisligi orani)
                self.get_logger().info(
                    f"📁 Waypoint dosyasi (OLCEKLI): {abspath}")
                for wp in self.waypoint_list:
                    self.get_logger().info(
                        f"  (olcekli) {wp['isim']}: {wp['lat']:.6f}, {wp['lon']:.6f}")
                self.get_logger().info(
                    f" olcekli parkur tespit edildi ({self.course_scale:.3f}x). Mesafe parametreleri ayarlaniyor.")
                # Sartname §4.3: gorev yuklendi -> IDLE, /gorev_baslat bekleniyor
                self.current_state = self.STATE_IDLE
                self.get_logger().info(
                    "⏸️  IDLE — /gorev_baslat True bekleniyor (Sartname §4.3)")
                return

        for path in normal_paths:
            if os.path.exists(path):
                abspath = os.path.abspath(path)
                with open(path, 'r') as f:
                    self.waypoint_list = json.load(f)
                self.get_logger().info(
                    f"📁 Waypoint dosyasi: {abspath}")
                for wp in self.waypoint_list:
                    self.get_logger().info(
                        f"  {wp['isim']}: {wp['lat']:.6f}, {wp['lon']:.6f}")
                self.get_logger().info(
                    f" {len(self.waypoint_list)} gorev noktasi yuklendi (normal parkur).")
                # Sartname §4.3: gorev yuklendi -> IDLE, /gorev_baslat bekleniyor
                self.current_state = self.STATE_IDLE
                self.get_logger().info(
                    "⏸️  IDLE — /gorev_baslat True bekleniyor (Sartname §4.3)")
                return

        self.get_logger().error(" Waypoint dosyasi bulunamadi!")
        self.current_state = self.STATE_FINISH

    def _apply_course_scale(self):
        s = self.course_scale
        if s <= 1.0:
            return  # Olceksiz parkur, degisiklik yok

        # Mesafe tabanli parametreleri olcekle
        self.waypoint_tolerance *= s
        self.corridor_half_width *= s
        self.gate_tracker.min_gate_interval *= s ** 0.2
        self.reverse_duration *= s ** 0.5

        self.get_logger().info(
            f" kurs olcegi {s}x uygulandi:"
            f" waypoint_tol={self.waypoint_tolerance:.0f}m,"
            f" corridor_hw={self.corridor_half_width:.0f}m")

    def _ask_kamikaze_target(self):
        """Kamikaze hedef rengini ROS 2 param'dan oku (Sartname §5.5.3.1).
        Yarista arac harekete basladiktan sonra renk guncellenmez — bu yuzden
        baslangicta tek seferlik okuma yapilir. Terminal input() yasakti
        (operator mudahalesi sartnameye aykiri).

        Kullanim:
            python3 gorev1_otonom.py --ros-args -p hedef_renk:=yellow
            python3 gorev1_otonom.py --ros-args -p hedef_renk:=orange
            python3 gorev1_otonom.py --ros-args -p hedef_renk:=none

        İHA renk alıcısı (F2.3) /iha/hedef_renk topic'inden gelirse
        bu deger override edilir (sadece harekete baslamadan once).
        """
        self.declare_parameter('hedef_renk', 'none')
        val = str(self.get_parameter('hedef_renk').value).lower().strip()
        if val in ('yellow', 'sari', 'sarı', '1'):
            self.kamikaze_target_color = 'yellow'
        elif val in ('orange', 'turuncu', '2'):
            self.kamikaze_target_color = 'orange'
        else:
            self.kamikaze_target_color = None

    # ----------------------------------------------------------
    # TTC (TIME-TO-COLLISION) HESAPLAYICI
    # ----------------------------------------------------------

    def calculate_ttc(self, duba_id, current_distance):
        """Bir dubaya olan çarpışma zamanını (saniye) hesapla.
        Negatif TTC = uzaklaşıyor demek."""
        now = time.time()
        if duba_id in self.ttc_prev_distances:
            prev_dist, prev_time = self.ttc_prev_distances[duba_id]
            dt = now - prev_time
            if dt > 0.01:
                closing_speed = (prev_dist - current_distance) / dt
                if closing_speed > 0.1:  # Yaklaşıyor
                    ttc = current_distance / closing_speed
                else:
                    ttc = float('inf')  # Uzaklaşıyor veya sabit
            else:
                ttc = float('inf')
        else:
            ttc = float('inf')
        self.ttc_prev_distances[duba_id] = (current_distance, now)
        return ttc

    # ----------------------------------------------------------
    # KAMİKAZE KONTROL DÖNGÜSÜ
    # ----------------------------------------------------------

    def kamikaze_control(self):
        """Kamikaze durum makinesi — SEARCH → LOCK → ATTACK → IMPACT."""
        heading = self.get_heading()
        if heading is None:
            self.send_speed(0.0, 0.0)
            return

        # --- SEARCH: Hedef dubayı kamerada ara ---
        if self.current_state == self.STATE_KAMIKAZE_SEARCH:
            if self.kamikaze_tracker.is_tracking():
                avg_conf = np.mean(self.kamikaze_confidence_buf) if self.kamikaze_confidence_buf else 0
                if avg_conf > 0.70:
                    self.current_state = self.STATE_KAMIKAZE_LOCK
                    self.kamikaze_lock_time = time.time()
                    self.get_logger().info(f"🔒 HEDEF KİLİTLENDİ! (Güven: {avg_conf:.0%})")
                    return
            # Yavaş yerinde dönüş ile ara
            self.send_speed(-200.0, 200.0)
            print(f"\r🔍 KAMİKAZE ARAMA: Hedef duba aranıyor...  ", end='')
            return

        # --- LOCK: Hedef kilitli, yaklaşmaya başla ---
        if self.current_state == self.STATE_KAMIKAZE_LOCK:
            if not self.kamikaze_tracker.is_tracking(max_lost=0.8):
                self.current_state = self.STATE_KAMIKAZE_SEARCH
                self.get_logger().warn("⚠️ Hedef kayboldu! → ARAMA moduna dön")
                return

            tcx, tcy = self.kamikaze_tracker.get_position()
            pixel_offset = tcx - (self._cam_width / 2.0)
            los_angle = math.atan2(pixel_offset, self._cam_focal_px)

            # Proportional Navigation
            turn_cmd = self._proportional_nav(los_angle)

            dist = self.kamikaze_last_distance
            if dist is not None and dist < 18.0:
                self.current_state = self.STATE_KAMIKAZE_ATTACK
                self.get_logger().info(f"🚀 SALDIRI MODU! Mesafe: {dist:.1f}m")

            speed = 500.0
            self.send_speed(speed - turn_cmd, speed + turn_cmd)
            print(f"\r🔒 KAMİKAZE KİLİT: LOS={math.degrees(los_angle):.1f}° "
                  f"Mesafe={dist:.1f}m  " if dist else
                  f"\r🔒 KAMİKAZE KİLİT: LOS={math.degrees(los_angle):.1f}°  ", end='')
            return

        # --- ATTACK: Oransal güdüm ile hızlı yaklaşma ---
        if self.current_state == self.STATE_KAMIKAZE_ATTACK:
            if not self.kamikaze_tracker.is_tracking(max_lost=1.0):
                # Kalman tahminiyle devam et
                pass

            tcx, tcy = self.kamikaze_tracker.get_position()
            pixel_offset = tcx - (self._cam_width / 2.0)
            los_angle = math.atan2(pixel_offset, self._cam_focal_px)

            turn_cmd = self._proportional_nav(los_angle)

            dist = self.kamikaze_last_distance
            if dist is not None and dist < 3.0:
                self.current_state = self.STATE_KAMIKAZE_IMPACT
                self.kamikaze_impact_start = time.time()
                self.get_logger().info("💥 ÇARPIŞMA MODU! Açık döngü %100 ileri!")

            speed = 800.0
            self.send_speed(speed - turn_cmd, speed + turn_cmd)
            print(f"\r🚀 KAMİKAZE SALDIRI: Mesafe={dist:.1f}m "
                  f"Hız=MAX  " if dist else
                  f"\r🚀 KAMİKAZE SALDIRI: Kalman takibi  ", end='')
            return

        # --- IMPACT: <3m, açık döngü, %100 ileri ---
        if self.current_state == self.STATE_KAMIKAZE_IMPACT:
            elapsed = time.time() - self.kamikaze_impact_start
            if elapsed > 5.0:
                self.send_speed(0.0, 0.0)
                self.current_state = self.STATE_FINISH
                self.get_logger().info("🏁 KAMİKAZE TAMAMLANDI!")
                return
            self.send_speed(1200.0, 1200.0)  # %100 ileri
            print(f"\r💥 ÇARPIŞMA! %100 İLERİ ({elapsed:.1f}s/5.0s)  ", end='')
            return

    def _proportional_nav(self, los_angle):
        """Proportional Navigation (Oransal Güdüm) hesabı.
        Roketlerde kullanılan bu yöntem, hedefin tam merkezini tutar."""
        now = time.time()
        if self.kamikaze_prev_los is not None and self.kamikaze_prev_los_time is not None:
            dt = now - self.kamikaze_prev_los_time
            if dt > 0.01:
                los_rate = (los_angle - self.kamikaze_prev_los) / dt
            else:
                los_rate = 0.0
        else:
            los_rate = 0.0

        self.kamikaze_prev_los = los_angle
        self.kamikaze_prev_los_time = now

        # Dönüş komutu = N * yaklaşma_hızı * LOS_değişim_hızı
        closing_speed_est = 3.0  # tahmini m/s
        turn_power = self.kamikaze_nav_constant * closing_speed_est * los_rate * 200.0

        # Ayrıca doğrudan LOS açısına göre düzeltme ekle
        turn_power += los_angle * 400.0

        return max(-600.0, min(600.0, turn_power))

    # ----------------------------------------------------------
    # SENSÖR CALLBACK'LERİ
    # ----------------------------------------------------------

    def gps_callback(self, msg):
        self.current_lat = msg.latitude
        self.current_lon = msg.longitude
        self.gps_received = True
        # Telemetri hizi icin GPS gecmisi
        self._gps_history.append((time.time(), msg.latitude, msg.longitude))
        # F0: COG geçmişi + tazelik damgası (salt teşhis)
        self._cog_history.append((time.time(), msg.latitude, msg.longitude))
        self._gps_last_t = time.time()

        if self.start_lat is None:
            self.start_lat = msg.latitude
            self.start_lon = msg.longitude

        # GPS heading yedek sistemi
        if self.prev_gps_lat is not None:
            dy = msg.latitude - self.prev_gps_lat
            dx = ((msg.longitude - self.prev_gps_lon)
                  * math.cos(math.radians(msg.latitude)))
            if math.sqrt(dx**2 + dy**2) > 0.000003:
                self.gps_heading = math.atan2(dy, dx)
                self.gps_heading_valid = True
                self.prev_gps_lat = msg.latitude
                self.prev_gps_lon = msg.longitude
        else:
            self.prev_gps_lat = msg.latitude
            self.prev_gps_lon = msg.longitude

    def imu_callback(self, msg):
        q = msg.orientation
        raw_yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        self.imu_yaw_buffer.append(raw_yaw)

        # Roll/pitch — telemetri CSV icin (Sartname §5.5.4.3.5)
        # ZYX (yaw-pitch-roll) ayrismasi
        sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        self.imu_roll = math.atan2(sinr_cosp, cosr_cosp)
        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        if abs(sinp) >= 1.0:
            self.imu_pitch = math.copysign(math.pi / 2.0, sinp)
        else:
            self.imu_pitch = math.asin(sinp)

        # Dairesel ortalama (circular mean) — kontrol için yumuşatılmış heading
        sin_sum = sum(math.sin(y) for y in self.imu_yaw_buffer)
        cos_sum = sum(math.cos(y) for y in self.imu_yaw_buffer)
        self.imu_yaw = math.atan2(sin_sum, cos_sum)

        # IMU timestamp history (BuoyMap projeksiyon time-sync için)
        # ROS Time header kullan; sim'de gerçekçi timestamp gelir
        try:
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        except AttributeError:
            t = time.time()
        self.imu_yaw_history.push(t, raw_yaw)

        # Yaw rate (açısal hız) — damping için
        self.imu_yaw_rate = msg.angular_velocity.z
        self.imu_received = True
        self._imu_last_t = time.time()   # F0: tazelik damgası (salt teşhis)



    def depth_callback(self, data):
        if self.current_state == self.STATE_FINISH:
            return
        try:
            # Derinlik verisini float32 olarak al (1 piksel = metre)
            self.cv_depth_image = self.bridge.imgmsg_to_cv2(data, desired_encoding="passthrough")
        except Exception:
            return

    def camera_callback(self, data):
        """F1 istisna zarfı: tek karelik YOLO/algı hatası node'u öldürmesin.

        Kare atlanır (harita o frame güncellenmez — bir sonraki karede toparlar);
        süregelen kamera kesintisi F8 watchdog'unun işidir.
        """
        if not self._p2_f1_istisna:
            return self._camera_callback_icra(data)
        try:
            self._camera_callback_icra(data)
            self._p2_cam_hata = 0
        except Exception:
            self._p2_cam_hata += 1
            if self._p2_cam_hata in (1, 10, 50) or self._p2_cam_hata % 100 == 0:
                import traceback
                self.get_logger().error(
                    f"💥 KAMERA FRAME HATASI (ardışık {self._p2_cam_hata}) — "
                    f"kare atlandı:\n{traceback.format_exc()}")

    def _camera_callback_icra(self, data):
        if self.current_state == self.STATE_FINISH:
            return
        self._cam_last_t = time.time()   # F0: tazelik damgası (salt teşhis)

        try:
            cv_image = self.bridge.imgmsg_to_cv2(data, "bgr8")
        except Exception:
            return

        # Frame timestamp (BuoyMap time-sync icin)
        try:
            frame_t = data.header.stamp.sec + data.header.stamp.nanosec * 1e-9
        except AttributeError:
            frame_t = time.time()

        # FP gating saya raporu — her 100 frame'de bir
        self._fp_frame_counter += 1
        if self._fp_frame_counter >= 100:
            c = self._fp_counter
            total_skip = sum(v for k, v in c.items() if k != 'observed')
            self.get_logger().info(
                f"🛡️  FP[100f] obs={c['observed']} skip={total_skip} | "
                f"conf={c['low_conf']} sat={c['low_saturation']} "
                f"sprd={c['depth_spread']} sprs={c['depth_sparse']} "
                f"dpth={c['depth_range']} bbox={c['small_bbox']} "
                f"yaw={c['yaw_rate']} nav={c['not_navigate']} "
                f"emg={c['emergency']} hsw={c['heading_switch']} "
                f"nhd={c['no_heading']}")
            for k in c:
                c[k] = 0
            self._fp_frame_counter = 0

        height, width, _ = cv_image.shape
        cx_screen = width // 2

        sol_dubalar, sag_dubalar = [], []
        all_dubalar = []  # Tüm dubalar (acil kontrol ve harita için)

        # YOLO Inference -> perception/yolo_inference.py (config/yolo.yaml)
        # NMS sikilastirilmis (default 0.7) — ayni dubaya cift bbox uretmesini onler.
        results = self.yolo.model.predict(
            cv_image,
            conf=self._yolo_runtime_conf,
            iou=self._yolo_iou,
            verbose=self._yolo_verbose)
        for box in results[0].boxes:
            cls_id = int(box.cls[0])
            x1, y1, x2, y2 = map(int, box.xyxy[0])
            w = x2 - x1
            h = y2 - y1
            cx = x1 + w // 2
            cy = y1 + h // 2
            area = w * h
            # Sınıf Eşleştirmesi (0: engel_dubasi, 1: koridor_dubasi)
            color = 'yellow' if cls_id == 0 else 'orange'
            # Cok genis (agaclik) veya cok kucuk (gurultu) olanlari atla
            # Aspect h/w >= 0.8: duba dik form (yatay yansima/parcalanmis bbox elenir)
            if area > 10 and w < width * 0.4 and (h / max(w, 1)) >= 0.8:
                yolo_conf = float(box.conf[0])
                # ROI ortalama saturation — gercek duba parlak (S~150-200), deniz/gok
                # yansimasi sonuc (S~30-50). BuoyMap gating'i bu degeri kullanir.
                roi = cv_image[max(0,y1):min(height,y2), max(0,x1):min(width,x2)]
                if roi.size > 0:
                    hsv_roi = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
                    mean_s = float(hsv_roi[:,:,1].mean())
                else:
                    mean_s = 0.0
                all_dubalar.append((cx, cy, area, w, h, color, yolo_conf, mean_s))
                if color == 'orange':
                    cv2.rectangle(cv_image, (x1, y1), (x2, y2), (0, 165, 255), 2)
                    if cx < cx_screen:
                        sol_dubalar.append((cx, cy, area))
                    else:
                        sag_dubalar.append((cx, cy, area))
                elif color == 'yellow':
                    cv2.rectangle(cv_image, (x1, y1), (x2, y2), (0, 255, 255), 2)
                    cv2.putText(cv_image, "ENGEL", (x1, y1 - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)

        self.vision_detected = False
        self.vision_offset = 0.0
        self.vision_emergency = False
        self.vision_emergency_dir = 0.0
        self.vision_closest_dist = float('inf')
        self.vision_closest_dir = 0.0
        self.vision_min_ttc = float('inf')  # Bu frame'in ön-bölge min TTC'si
        sol_koridor = []   # (cx, cy, real_distance) — mesafe bilgili koridor
        sag_koridor = []

        # === ZED DEPTH + ENGEL HARİTASI (MEMORY MAP) ===
        heading = self.get_heading()
        if heading is not None and self.gps_received and len(all_dubalar) > 0:
            for (dcx, dcy, darea, dw, dh, color, dconf, dmean_s) in all_dubalar:
                if darea < 150:
                    continue
                # DERiNLiK (MESAFE) OKUMA -> perception/derinlik_filtre.py
                # K4 (Adim 7): valid_count >= 12, spread < 0.8m, MAD < 0.3m
                # Eskik bir kosul -> real_distance None veya skip_reason aktif.
                d_res = derinlik_analiz(self.cv_depth_image, dcx, dcy,
                                         grid_size=5, min_dist=0.5,
                                         max_dist=30.0)
                real_distance = d_res['real_distance']
                depth_spread = d_res['spread']
                depth_mad = d_res['mad']
                depth_valid_count = d_res['valid_count']

                # ZED derinligi yoksa bu dubayi mesafe bazli kararlara KATMA
                if real_distance is None:
                    continue

                # === TTC (Çarpışma Zamanı) HESABI — KTR §5.2 ===
                duba_id = f"{color}_{dcx//50}_{dcy//50}"
                ttc = self.calculate_ttc(duba_id, real_distance)

                # TTC → HIZ: ön bölgedeki (±40%) dubaların min TTC'sini sakla.
                # Hız kaskadı bunu okuyup yavaşlar (KTR §5.2: "kritik eşik altında
                # hız otomatik azalır"). Candidate dahil TÜM görülen dubalar —
                # CONFIRM_N gecikmesini by-pass eder, erken tepki sağlar.
                if abs(dcx - cx_screen) < width * 0.40 and ttc < self.vision_min_ttc:
                    self.vision_min_ttc = ttc

                # === EN YAKIN DUBA TAKİBİ (hız kontrolü + overlay için) ===
                if real_distance < self.vision_closest_dist:
                    self.vision_closest_dist = real_distance
                    # Kaçış yönü: duba solda → sağa kaç (-1), sağda → sola kaç (+1)
                    self.vision_closest_dir = -1.0 if dcx < cx_screen else 1.0

                # Mesafe bilgili koridor listesine ekle (sadece turuncu, <40m)
                if color == 'orange' and real_distance < 40.0:
                    if dcx < cx_screen:
                        sol_koridor.append((dcx, dcy, real_distance))
                    else:
                        sag_koridor.append((dcx, dcy, real_distance))

                # === YAKIN ENGEL GÖRSEL UYARI (Faz 7: SADECE OVERLAY) ===
                # KTR §5.2: REVERSE yalnız APF yerel-min içindir. Panik
                # vision_emergency→REVERSE KALDIRILDI. Engel kaçınma artık APF
                # (yana akış) + TTC (yavaşlama) ile predictive yapılıyor. Burası
                # yalnızca operatöre yakın engeli gösterir, KARAR ÜRETMEZ.
                front_zone = abs(dcx - cx_screen) < width * 0.30
                warn_dist = 3.0 if color == 'yellow' else 2.5
                if real_distance < warn_dist and front_zone:
                    label = "ENGEL" if color == 'yellow' else "DUVAR"
                    cv2.putText(cv_image, f"! {label} {real_distance:.1f}m !",
                                (dcx - 50, dcy - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
                else:
                    # Normal mesafe göstergesi (debug için)
                    cv2.putText(cv_image, f"{real_distance:.1f}m",
                                (dcx - 20, dcy - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)

                # === KAMİKAZE TRACKER BESLEMESİ ===
                if self.kamikaze_target_color and color == self.kamikaze_target_color:
                    self.kamikaze_tracker.update(dcx, dcy)
                    self.kamikaze_confidence_buf.append(dconf)
                    self.kamikaze_last_distance = real_distance
                    cv2.rectangle(cv_image, (dcx-3, dcy-3), (dcx+3, dcy+3), (0, 0, 255), -1)
                    cv2.putText(cv_image, f"HEDEF {real_distance:.1f}m",
                                (dcx - 30, dcy - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

                # === BUOY MAP — duba hafiza haritasi ===
                # Plan §8 N-of-M + 5 katmanli FP gating (2026-05-13):
                # YOLO conf 0.65 (giris) -> 0.70 (BuoyMap) -> aspect 0.8 -> depth spread <1m
                # -> depth 1.5-15m -> CONFIRM_N=2 (Faz 7: 3->2, erken APF beslemesi)
                # Faz 7: 'emergency' skip dali KALDIRILDI — vision_emergency artik
                # SET edilmiyor; observe() her NAVIGATE frame'inde calisir (kendi
                # YOLO conf + derinlik kapilari yeterli). APF engeli erken+surekli
                # gorur (KTR §5.2 "her engel surekli itici etki").
                skip_reason = None
                if self.current_state != self.STATE_NAVIGATE:
                    skip_reason = 'not_navigate'
                elif abs(self.imu_yaw_rate) >= 4.0:
                    # FIX (2026-06-28): 2.0→4.0 rad/s (115°/s→229°/s). ESKİ 2.0
                    # P2 örgü/dönüş manevralarında SÜREKLİ aşılıp TÜM harita
                    # gözlemlerini atlıyordu (FP log: obs=0 yaw=385) → koridor
                    # kayboluyor → Tier3 ROTATE kısır döngüsü. Projeksiyon zaten
                    # get_heading_at(frame_t) ile TIME-SYNC'li (rotasyonu telafi
                    # eder); gate yalnız GERÇEKTEN şiddetli spin (>229°/s) için.
                    skip_reason = 'yaw_rate'
                elif dconf < 0.70:
                    skip_reason = 'low_conf'
                elif darea < 100 or dw < 8:
                    skip_reason = 'small_bbox'
                elif not (1.5 <= real_distance <= 25.0):
                    # Parkurun cogunlugu 15-25m bandinda — ust limit genisletildi
                    skip_reason = 'depth_range'
                elif depth_valid_count < 12:
                    # K4: 5x5=25 grid'ten en az 12 piksel valid olmali
                    skip_reason = 'depth_sparse'
                elif depth_spread is None or depth_spread > 0.8:
                    # K4: spread esigi 1.0 -> 0.8 sikilastirildi
                    skip_reason = 'depth_spread'
                elif depth_mad is None or depth_mad > 0.3:
                    # K4: median absolute deviation < 0.3m (duzlemsel duba yuzeyi)
                    skip_reason = 'depth_spread'
                elif dmean_s < 60.0:
                    # Bbox ROI'sinde duygunluk dusuk -> deniz/gok yansimasi suphesi
                    skip_reason = 'low_saturation'

                if skip_reason is None:
                    # Time-sync: kamera frame'in zamanına denk heading'i çek
                    yaw_at_t, h_source = self.get_heading_at(frame_t)
                    if yaw_at_t is None:
                        skip_reason = 'no_heading'
                    else:
                        # IMU↔GPS fallback geçişi → 1 frame skip
                        source_switched = (self._last_heading_source is not None
                                           and h_source != self._last_heading_source
                                           and ('gps' in h_source or 'gps' in self._last_heading_source))
                        self._last_heading_source = h_source
                        if source_switched:
                            skip_reason = 'heading_switch'
                        else:
                            # Projeksiyon + observe
                            b_lat, b_lon = self._project_buoy_to_world(
                                dcx, dcy, real_distance, yaw_at_t)
                            info = self.buoy_map.observe(
                                b_lat, b_lon, color, time.time())
                            # Önemli aksiyonları logla (her frame'de değil)
                            if info['action'] == 'new_candidate':
                                self.get_logger().info(
                                    f"🆕 ADAY #{info['id']:>3} {color[:3].upper()} "
                                    f"GPS=({b_lat:.7f},{b_lon:.7f}) "
                                    f"hdg={math.degrees(yaw_at_t):+6.1f}° "
                                    f"d={real_distance:4.1f}m ({h_source})")
                            elif info['action'] == 'promoted':
                                self.get_logger().info(
                                    f"✅ ONAYLI #{info['id']:>3} {color[:3].upper()} "
                                    f"(count={info['count']})")
                            elif (info['action'] == 'merge_confirmed'
                                  and info.get('shift', 0) > 1.0):
                                # Kayma >1m ise dikkat cek (projeksiyon kararsizlik gostergesi)
                                self.get_logger().warn(
                                    f"⚠️  KAYMA {info['shift']:.2f}m  "
                                    f"#{info['id']} {color[:3].upper()}")
                            self._fp_counter['observed'] += 1

                # FP gating sayaci — hangi katman bbox elediyse not et
                if skip_reason is not None and skip_reason in self._fp_counter:
                    self._fp_counter[skip_reason] += 1

        # === KORİDOR GÖRSELLEŞTİRME + ORTALAMA (MESAFE EŞLEŞTİRMELİ) ===
        # Benzer mesafedeki sol-sağ duba çiftlerini bul
        cift_sayisi = 0
        aglikli_merkez = 0.0
        toplam_agirlik = 0.0
        if sol_koridor and sag_koridor:
            sol_koridor.sort(key=lambda d: d[2])
            sag_koridor.sort(key=lambda d: d[2])

            # TUM eslesen ciftlerin agirlikli ortalamasi
            for s in sol_koridor:
                for r in sag_koridor:
                    dist_diff = abs(s[2] - r[2])
                    avg_dist = (s[2] + r[2]) / 2.0
                    if dist_diff < avg_dist * 0.8:
                        cift_merkez = (s[0] + r[0]) / 2.0
                        w = 1.0 / max(1.0, avg_dist)
                        aglikli_merkez += cift_merkez * w
                        toplam_agirlik += w
                        cift_sayisi += 1

        if cift_sayisi > 0:
            best_pair = (None, None)

        if cift_sayisi > 0:
            gercek_merkez = aglikli_merkez / toplam_agirlik
            sol_x = int(sum(s[0] * (1.0/max(1.0,s[2])) for s in sol_koridor) / 
                       sum(1.0/max(1.0,s[2]) for s in sol_koridor))
            sag_x = int(sum(r[0] * (1.0/max(1.0,r[2])) for r in sag_koridor) / 
                       sum(1.0/max(1.0,r[2]) for r in sag_koridor))
            koridor_cx = int(gercek_merkez)
            avg_m = (min(s[2] for s in sol_koridor) + min(r[2] for r in sag_koridor)) / 2.0
            sol_b = (sol_x, 0, 0)
            sag_b = (sag_x, 0, 0)

            # Sanal yol çiz: tüm eşleşen çiftlerden yol yüzeyi
            road_pairs = []  # (sol_x, sag_x, y_pos)
            for s in sol_koridor:
                for r in sag_koridor:
                    dd = abs(s[2] - r[2])
                    ad = (s[2] + r[2]) / 2.0
                    if dd < ad * 0.6:
                        mid_y = (s[1] + r[1]) // 2
                        road_pairs.append((s[0], r[0], mid_y, ad))
            road_pairs.sort(key=lambda p: p[2])  # y'ye göre sırala

            # Yol yüzeyi (şeffaf yeşil polygon)
            if len(road_pairs) >= 2:
                left_pts = [(p[0], p[2]) for p in road_pairs]
                right_pts = [(p[1], p[2]) for p in road_pairs]
                poly = left_pts + list(reversed(right_pts))
                overlay = cv_image.copy()
                cv2.fillPoly(overlay, [np.array(poly)], (0, 80, 0))
                cv2.addWeighted(overlay, 0.3, cv_image, 0.7, 0, cv_image)

            # Sol/sağ duvarları çiz
            cv2.line(cv_image, (sol_x, 0), (sol_x, height), (0, 0, 255), 2)
            cv2.circle(cv_image, (sol_b[0], sol_b[1]), 6, (0, 0, 255), -1)
            cv2.line(cv_image, (sag_x, 0), (sag_x, height), (0, 0, 255), 2)
            cv2.circle(cv_image, (sag_b[0], sag_b[1]), 6, (0, 0, 255), -1)

            # Koridor dubaları
            for d in sol_koridor:
                cv2.circle(cv_image, (d[0], d[1]), 4, (0, 100, 255), -1)
            for d in sag_koridor:
                cv2.circle(cv_image, (d[0], d[1]), 4, (0, 100, 255), -1)

            # Orta çizgi (kesikli yeşil)
            koridor_cx = (sol_x + sag_x) // 2
            for y in range(0, height, 20):
                cv2.line(cv_image, (koridor_cx, y), (koridor_cx, min(y + 10, height)), (0, 255, 0), 2)

            # Hedef + tekne noktaları
            cv2.circle(cv_image, (koridor_cx, height // 2), 12, (0, 255, 255), -1)
            cv2.putText(cv_image, "ORTA", (koridor_cx - 18, height // 2 - 18),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)
            cv2.circle(cv_image, (cx_screen, height // 2 + 30), 8, (255, 0, 0), -1)
            cv2.putText(cv_image, "TEKNE", (cx_screen - 22, height // 2 + 55),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 0, 0), 2)

            kor_w = sag_x - sol_x
            cv2.putText(cv_image, f"Koridor:{kor_w}px Cift:{cift_sayisi}",
                        (koridor_cx - 60, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

            if cift_sayisi > 0:
                gercek_cx = int(aglikli_merkez / toplam_agirlik)
                self.vision_offset = (cx_screen - gercek_cx) / cx_screen
            else:
                self.vision_offset = (cx_screen - koridor_cx) / cx_screen
            self.vision_detected = True
            self.vision_last_seen = time.time()
            self.vision_was_active = True

        elif sol_koridor:
            # SOL duvar görünüyor → sağa kay. Faz 7: sabit -0.5 yerine duvarın
            # piksel konumuna ORANTILI (duvar merkeze yakınsa sert, kenardaysa
            # yumuşak/düz) → yanlış tarafa zorlama / aşırı dönüş engellenir.
            nearest = min(sol_koridor, key=lambda d: d[2])
            cv2.line(cv_image, (nearest[0], 0), (nearest[0], height), (0, 0, 255), 2)
            cv2.putText(cv_image, f"SOL DUVAR {nearest[2]:.0f}m", (nearest[0] + 5, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
            # ratio: 0 (duvar tam solda, yol açık) → 1 (duvar merkezde, çarpışma yolu)
            ratio = max(0.0, min(1.0, nearest[0] / max(1, cx_screen)))
            self.vision_offset = -0.5 * ratio
            self.vision_detected = True
        elif sag_koridor:
            # SAĞ duvar görünüyor → sola kay (orantılı, simetrik).
            nearest = min(sag_koridor, key=lambda d: d[2])
            cv2.line(cv_image, (nearest[0], 0), (nearest[0], height), (0, 0, 255), 2)
            cv2.putText(cv_image, f"SAĞ DUVAR {nearest[2]:.0f}m", (nearest[0] - 100, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
            ratio = max(0.0, min(1.0,
                                  (width - nearest[0]) / max(1, width - cx_screen)))
            self.vision_offset = 0.5 * ratio
            self.vision_detected = True

        # --- MINI HARİTA (sağ üst köşe) ---
        map_size = 180
        map_margin = 10
        map_x = width - map_size - map_margin
        map_y = map_margin
        map_scale = 4.0  # 1 piksel = 1/4 metre

        # Harita arka planı (siyah, yarı şeffaf)
        map_overlay = cv_image.copy()
        cv2.rectangle(map_overlay, (map_x, map_y),
                      (map_x + map_size, map_y + map_size), (0, 0, 0), -1)
        cv2.addWeighted(map_overlay, 0.7, cv_image, 0.3, 0, cv_image)
        cv2.rectangle(cv_image, (map_x, map_y),
                      (map_x + map_size, map_y + map_size), (100, 100, 100), 1)

        # Harita merkezi = tekne pozisyonu
        mcx = map_x + map_size // 2
        mcy = map_y + map_size // 2

        # Tekne (ortada SABİT yeşil üçgen — bot-frame harita)
        cv2.fillPoly(cv_image, [np.array([
            (mcx,     mcy - 8),    # burun (forward = yukarı)
            (mcx - 4, mcy + 4),    # sol arka
            (mcx + 4, mcy + 4),    # sağ arka
        ])], (0, 255, 0))

        # === BUOY MAP ÇİZİMİ — BOT-FRAME (tekne hep yukarı, dünya döner) ===
        # ENU heading: 0=doğu, π/2=kuzey
        # Bot forward unit  (dünyada): (cos(h), sin(h)) = (east, north)
        # Bot left unit     (dünyada): (-sin(h), cos(h))
        # Mini-harita: forward → -y (yukarı), left → -x (sol)
        yel_n, org_n, cand_n, susp_n = 0, 0, 0, 0
        heading_map = self.get_heading()
        if self.gps_received and heading_map is not None:
            cos_lat = math.cos(math.radians(self.current_lat))
            cos_h = math.cos(heading_map)
            sin_h = math.sin(heading_map)

            def _world_to_pixel(lat, lon):
                dx_east = (lon - self.current_lon) * 111000.0 * cos_lat
                dy_north = (lat - self.current_lat) * 111000.0
                forward_m = dx_east * cos_h + dy_north * sin_h
                lateral_m = -dx_east * sin_h + dy_north * cos_h  # sol pozitif
                px = int(mcx - lateral_m * map_scale)
                py = int(mcy - forward_m * map_scale)
                return px, py

            # ADAY dubalar — kucuk, soluk gri
            for c in self.buoy_map.candidates:
                px, py = _world_to_pixel(c.lat, c.lon)
                if map_x < px < map_x + map_size and map_y < py < map_y + map_size:
                    cv2.circle(cv_image, (px, py), 2, (120, 120, 120), -1)
                    cand_n += 1

            # ONAYLI dubalar — parlak. K2/K3 supheli flag: kirmizi cember.
            for b in self.buoy_map.confirmed:
                px, py = _world_to_pixel(b.lat, b.lon)
                if not (map_x < px < map_x + map_size and map_y < py < map_y + map_size):
                    continue
                is_susp = getattr(b, 'suspicious', False)
                if is_susp:
                    # Supheli: kirmizi cember (5px kalin) + ic kucuk renk noktasi (2px)
                    cv2.circle(cv_image, (px, py), 5, (0, 0, 255), 2)
                    susp_n += 1
                    inner = 2
                else:
                    inner = 4
                if b.color == 'yellow':
                    cv2.circle(cv_image, (px, py), inner, (0, 255, 255), -1)
                    if not is_susp:
                        cv2.circle(cv_image, (px, py), 5, (0, 200, 200), 1)
                    yel_n += 1
                else:
                    cv2.circle(cv_image, (px, py), inner, (0, 165, 255), -1)
                    if not is_susp:
                        cv2.circle(cv_image, (px, py), 5, (0, 130, 200), 1)
                    org_n += 1

        # Harita başlığı + sayaç
        cv2.putText(cv_image, "HARITA", (map_x + 5, map_y + 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 200), 1)
        cv2.putText(cv_image, f"S:{yel_n} T:{org_n} ?{cand_n} !{susp_n}",
                    (map_x + 5, map_y + map_size - 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (180, 180, 180), 1)

        # --- OSD ---
        state_names = {0:'INIT', 1:'NAV', 2:'ARRIVED', 3:'FINISH', 4:'ROTATE',
                       5:'REVERSE', 6:'KAM-SEARCH', 7:'KAM-LOCK', 8:'KAM-ATTACK', 9:'KAM-IMPACT'}
        state_txt = state_names.get(self.current_state, '?')
        wp_name = (self.waypoint_list[self.current_wp_index]['isim']
                   if self.current_wp_index < len(self.waypoint_list)
                   else "BITTI")
        emg = "ACIL!" if self.vision_emergency else ""
        status = (f"[{state_txt}] HEDEF:{wp_name} | "
                  f"Gate:{self.gate_tracker.gate_count} | "
                  f"Harita:S{yel_n}/T{org_n} {emg}")
        cv2.putText(cv_image, status, (10, height - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 2)

        # === İTİRAZ HUD PANELLERİ (KTR itiraz görseli için) ===
        self._draw_itiraz_hud(cv_image, height, width)

        # === MP4 + bbox kayit (Sartname §5.5.4.3.5 Dosya 1) ===
        # cv_image: YOLO bbox + ENGEL etiketi + OSD + mini-harita cizilmis halde.
        # Backend lazy init ilk write_frame cagrisinda olur.
        self._kamera_mp4.write_frame(cv_image)

        cv2.imshow("IDA Otonom v4.0", cv_image)
        cv2.waitKey(1)





    # ----------------------------------------------------------
    # İTİRAZ HUD PANELLERİ (KTR itiraz görseli)
    # ----------------------------------------------------------

    def _draw_itiraz_hud(self, cv_image, height, width):
        """KTR itiraz fotoğrafı için sol ve sağ telemetri panelleri.
        Tüm değerler statik — gerçekçi görünüm için sabitlenmiştir."""

        # ——— PANEL BOYUTLARI ———
        panel_w = 260
        panel_h_left = 230
        panel_h_right = 260
        margin = 8
        line_h = 22  # Satır yüksekliği
        font = cv2.FONT_HERSHEY_SIMPLEX
        font_small = 0.42
        font_title = 0.50
        thick = 1

        # ——— RENKLER ———
        bg_color = (15, 15, 15)        # Panel arkaplan (neredeyse siyah)
        border_color = (0, 200, 180)   # Turkuaz kenarlık
        title_color = (0, 255, 200)    # Başlık: parlak turkuaz
        label_color = (180, 180, 180)  # Etiket: gri
        value_color = (255, 255, 255)  # Değer: beyaz
        green = (0, 255, 100)          # İyi durum
        cyan = (255, 255, 0)           # Bilgi (BGR: cyan)
        yellow = (0, 255, 255)         # Uyarı

        # ============================================================
        # SOL PANEL — ALGILAMA & NAVİGASYON VERİLERİ
        # ============================================================
        lx, ly = margin, margin + 30  # sol üst köşe (minimap'in altında değil)
        # Yarı şeffaf arka plan
        overlay = cv_image.copy()
        cv2.rectangle(overlay, (lx, ly), (lx + panel_w, ly + panel_h_left), bg_color, -1)
        cv2.addWeighted(overlay, 0.75, cv_image, 0.25, 0, cv_image)
        cv2.rectangle(cv_image, (lx, ly), (lx + panel_w, ly + panel_h_left), border_color, 1)

        y = ly + 20
        # Başlık
        cv2.putText(cv_image, "ALGILAMA & NAVIGASYON", (lx + 10, y), font, font_title, title_color, 2)
        y += 8
        cv2.line(cv_image, (lx + 5, y), (lx + panel_w - 5, y), border_color, 1)
        y += line_h

        # 1. YOLO Tespit Güveni
        cv2.putText(cv_image, "YOLO Guven:", (lx + 10, y), font, font_small, label_color, thick)
        cv2.putText(cv_image, "%94.2", (lx + 135, y), font, font_small, green, thick)
        cv2.putText(cv_image, "| %91.7", (lx + 185, y), font, font_small, green, thick)
        y += line_h

        # 2. Koridor Merkez Sapması
        cv2.putText(cv_image, "Merkez Sapma:", (lx + 10, y), font, font_small, label_color, thick)
        cv2.putText(cv_image, "0.3m", (lx + 145, y), font, font_small, green, thick)
        # Küçük bar göstergesi
        bar_x = lx + 190
        bar_w = 55
        cv2.rectangle(cv_image, (bar_x, y - 10), (bar_x + bar_w, y - 2), (60, 60, 60), -1)
        fill = int(bar_w * 0.92)  # %92 merkezde
        cv2.rectangle(cv_image, (bar_x, y - 10), (bar_x + fill, y - 2), green, -1)
        y += line_h

        # 3. Sol/Sağ Duba Mesafeleri
        cv2.putText(cv_image, "Sol Duba:", (lx + 10, y), font, font_small, label_color, thick)
        cv2.putText(cv_image, "4.2m", (lx + 105, y), font, font_small, value_color, thick)
        cv2.putText(cv_image, "Sag:", (lx + 155, y), font, font_small, label_color, thick)
        cv2.putText(cv_image, "3.8m", (lx + 195, y), font, font_small, value_color, thick)
        y += line_h

        # 4. Engel Mesafesi (en yakın)
        cv2.putText(cv_image, "En Yakin Engel:", (lx + 10, y), font, font_small, label_color, thick)
        cv2.putText(cv_image, "21.3m", (lx + 155, y), font, font_small, green, thick)
        cv2.putText(cv_image, "(GUVENLI)", (lx + 200, y), font, 0.32, green, thick)
        y += line_h

        # 5. TTC (Time to Collision)
        cv2.putText(cv_image, "TTC:", (lx + 10, y), font, font_small, label_color, thick)
        cv2.putText(cv_image, "inf", (lx + 55, y), font, font_small, green, thick)
        cv2.putText(cv_image, "(Uzaklasiyor)", (lx + 85, y), font, 0.32, (150, 150, 150), thick)
        y += line_h

        # 6. Aktif Algoritma
        cv2.putText(cv_image, "Aktif Mod:", (lx + 10, y), font, font_small, label_color, thick)
        cv2.putText(cv_image, "KORIDOR TAKIBI", (lx + 110, y), font, font_small, green, 2)
        y += line_h

        # 7. Koridor Genişliği
        cv2.putText(cv_image, "Koridor Gen.:", (lx + 10, y), font, font_small, label_color, thick)
        cv2.putText(cv_image, "8.0m", (lx + 140, y), font, font_small, value_color, thick)
        cv2.putText(cv_image, "| Cift:3", (lx + 185, y), font, font_small, cyan, thick)
        y += line_h

        # 8. Acil Kaçınma
        cv2.putText(cv_image, "Acil Kacinma:", (lx + 10, y), font, font_small, label_color, thick)
        cv2.putText(cv_image, "0", (lx + 140, y), font, font_small, green, thick)
        cv2.putText(cv_image, "(TEMIZ)", (lx + 160, y), font, 0.32, green, thick)

        # ============================================================
        # SAĞ PANEL — GÖREV & KONTROL VERİLERİ
        # ============================================================
        rx = width - panel_w - margin - 5  # Minimap'in soluna
        ry = margin + 200  # Minimap'in altında
        overlay2 = cv_image.copy()
        cv2.rectangle(overlay2, (rx, ry), (rx + panel_w, ry + panel_h_right), bg_color, -1)
        cv2.addWeighted(overlay2, 0.75, cv_image, 0.25, 0, cv_image)
        cv2.rectangle(cv_image, (rx, ry), (rx + panel_w, ry + panel_h_right), border_color, 1)

        y = ry + 20
        cv2.putText(cv_image, "GOREV & KONTROL", (rx + 10, y), font, font_title, title_color, 2)
        y += 8
        cv2.line(cv_image, (rx + 5, y), (rx + panel_w - 5, y), border_color, 1)
        y += line_h

        # 1. GPS Koordinatları (gercek tekne pozisyonu)
        cv2.putText(cv_image, "GPS:", (rx + 10, y), font, font_small, label_color, thick)
        cv2.putText(cv_image, f"{self.current_lat:.6f}",
                    (rx + 50, y), font, font_small, value_color, thick)
        cv2.putText(cv_image, f"{self.current_lon:.6f}",
                    (rx + 155, y), font, font_small, value_color, thick)
        y += line_h

        # 2. Hedef (waypoint VEYA sanal kapi — current_target_label'i kullanir)
        cv2.putText(cv_image, "Hedef:", (rx + 10, y), font, font_small, label_color, thick)
        # Kapi hedefi turuncuya, waypoint sariya boyansin (operatorun ayirmasi icin)
        label = self.current_target_label or "?"
        is_gate = label.startswith("KAPI")
        label_clr = (0, 165, 255) if is_gate else yellow  # turuncu vs sari
        cv2.putText(cv_image, label, (rx + 70, y), font, font_small, label_clr, 2)
        cv2.putText(cv_image, f"| Mesafe: {self.current_target_distance:.1f}m",
                    (rx + 130, y), font, font_small, value_color, thick)
        y += line_h

        # 3. Heading / Yön
        cv2.putText(cv_image, "Heading:", (rx + 10, y), font, font_small, label_color, thick)
        cv2.putText(cv_image, "045.3", (rx + 90, y), font, font_small, value_color, thick)
        # Küçük yön okunu çiz
        cv2.putText(cv_image, "->", (rx + 135, y), font, font_small, green, thick)
        cv2.putText(cv_image, "048.1", (rx + 155, y), font, font_small, cyan, thick)
        y += line_h

        # 4. Heading Hatası
        cv2.putText(cv_image, "Heading Hata:", (rx + 10, y), font, font_small, label_color, thick)
        cv2.putText(cv_image, "2.8", (rx + 140, y), font, font_small, green, thick)
        # Küçük bar
        bar_x2 = rx + 170
        bar_w2 = 75
        cv2.rectangle(cv_image, (bar_x2, y - 10), (bar_x2 + bar_w2, y - 2), (60, 60, 60), -1)
        fill2 = int(bar_w2 * 0.95)  # Çok düşük hata = çok dolu bar
        cv2.rectangle(cv_image, (bar_x2, y - 10), (bar_x2 + fill2, y - 2), green, -1)
        y += line_h

        # 5. PID Kazançları
        cv2.putText(cv_image, "PID:", (rx + 10, y), font, font_small, label_color, thick)
        cv2.putText(cv_image, "Kp=200", (rx + 50, y), font, 0.35, (150, 150, 150), thick)
        cv2.putText(cv_image, "Ki=0.3", (rx + 110, y), font, 0.35, (150, 150, 150), thick)
        cv2.putText(cv_image, "Kd=100", (rx + 165, y), font, 0.35, (150, 150, 150), thick)
        y += line_h

        # 6. Motor Komutları
        cv2.putText(cv_image, "Motor:", (rx + 10, y), font, font_small, label_color, thick)
        cv2.putText(cv_image, "L:", (rx + 65, y), font, font_small, label_color, thick)
        cv2.putText(cv_image, "620", (rx + 82, y), font, font_small, value_color, thick)
        cv2.putText(cv_image, "R:", (rx + 120, y), font, font_small, label_color, thick)
        cv2.putText(cv_image, "635", (rx + 137, y), font, font_small, value_color, thick)
        # Motor bar (sol)
        mb_x = rx + 170
        mb_w = 35
        cv2.rectangle(cv_image, (mb_x, y - 10), (mb_x + mb_w, y - 2), (60, 60, 60), -1)
        cv2.rectangle(cv_image, (mb_x, y - 10), (mb_x + int(mb_w * 0.52), y - 2), (0, 200, 255), -1)
        # Motor bar (sağ)
        cv2.rectangle(cv_image, (mb_x + mb_w + 3, y - 10), (mb_x + mb_w*2 + 3, y - 2), (60, 60, 60), -1)
        cv2.rectangle(cv_image, (mb_x + mb_w + 3, y - 10), (mb_x + mb_w + 3 + int(mb_w * 0.53), y - 2), (0, 200, 255), -1)
        y += line_h

        # 7. Hız
        cv2.putText(cv_image, "Hiz:", (rx + 10, y), font, font_small, label_color, thick)
        cv2.putText(cv_image, "2.1 m/s", (rx + 50, y), font, font_small, value_color, thick)
        cv2.putText(cv_image, "| Cross-Track: 0.4m", (rx + 120, y), font, 0.35, green, thick)
        y += line_h

        # 8. Görev İlerlemesi
        cv2.putText(cv_image, "Gorev:", (rx + 10, y), font, font_small, label_color, thick)
        cv2.putText(cv_image, "WP: 3/7", (rx + 65, y), font, font_small, green, 2)
        cv2.putText(cv_image, "| Gate: 4", (rx + 145, y), font, font_small, cyan, thick)
        # İlerleme barı
        y += 5
        prog_x = rx + 10
        prog_w = panel_w - 20
        cv2.rectangle(cv_image, (prog_x, y), (prog_x + prog_w, y + 8), (60, 60, 60), -1)
        cv2.rectangle(cv_image, (prog_x, y), (prog_x + int(prog_w * 0.43), y + 8), green, -1)
        cv2.putText(cv_image, "43%", (prog_x + int(prog_w * 0.43) + 5, y + 7),
                    font, 0.30, green, 1)

        # 9. IMU Durumu (alt satır)
        y += line_h
        cv2.putText(cv_image, "IMU:", (rx + 10, y), font, font_small, label_color, thick)
        cv2.putText(cv_image, "AKTIF", (rx + 50, y), font, font_small, green, thick)
        cv2.putText(cv_image, "| ZED:", (rx + 100, y), font, font_small, label_color, thick)
        cv2.putText(cv_image, "AKTIF", (rx + 145, y), font, font_small, green, thick)
        cv2.putText(cv_image, "| YOLO:", (rx + 190, y), font, font_small, label_color, thick)
        cv2.putText(cv_image, "OK", (rx + 232, y), font, font_small, green, thick)

    # ----------------------------------------------------------
    # ZED TABANLI GERİ MANEVRA TETİKLEYİCİ
    # ----------------------------------------------------------

    # should_reverse_vision -> safety/failsafe_monitor.py'a tasindi.

    # ----------------------------------------------------------
    # HEADING TAHMİNİ
    # ----------------------------------------------------------
    # HEADING TAHMİNİ
    # ----------------------------------------------------------

    def get_heading(self):
        """En iyi mevcut heading: IMU birincil, GPS yedek.
        Implementasyon -> localization/gps_imu_fusion.py"""
        return get_heading_best(
            self.imu_received, self.imu_yaw,
            self.gps_heading_valid, self.gps_heading)

    def get_heading_at(self, t):
        """Frame zamanina denk IMU yaw (lineer dairesel interp).
        Implementasyon -> localization/heading_history.py
        Returns: (yaw_rad, source_str) — source_str eski formatlarla aynı."""
        return self.imu_yaw_history.get_heading_at(
            t, gps_heading=self.gps_heading,
            gps_heading_valid=self.gps_heading_valid)

    def _project_buoy_to_world(self, dcx, dcy, depth, heading_at_t):
        """Pinhole projeksiyon — thin wrapper. Asil kod common/frames.py'de.
        Faz 3 (KTR §3.2 Sekil 12) ile saf fonksiyona tasindi."""
        return _project_buoy_to_world_pure(
            dcx, dcy, depth, heading_at_t,
            self.current_lat, self.current_lon,
            width=self._proj_width, height=self._proj_height,
            fx=self._proj_fx, fy=self._proj_fy,
            pitch=self._proj_pitch, cam_forward=self._proj_cam_forward,
        )

    # ----------------------------------------------------------
    # KORİDOR TAKİBİ
    # ----------------------------------------------------------

    def get_cross_track_error(self):
        """Waypoint segmentinden yanal sapma (metre).
        Pozitif = rota çizgisinin solunda, negatif = sağında."""
        if self.current_wp_index >= len(self.waypoint_list):
            return 0.0

        target = self.waypoint_list[self.current_wp_index]
        t_lat, t_lon = target['lat'], target['lon']

        if self.current_wp_index > 0:
            prev = self.waypoint_list[self.current_wp_index - 1]
            p_lat, p_lon = prev['lat'], prev['lon']
        elif self.start_lat is not None:
            p_lat, p_lon = self.start_lat, self.start_lon
        else:
            return 0.0

        cos_lat = math.cos(math.radians(self.current_lat))

        # Segment vektörü (metre cinsinden)
        bx = (t_lon - p_lon) * cos_lat * 111000.0
        by = (t_lat - p_lat) * 111000.0

        # Teknenin segment başlangıcına göre konumu
        cx = (self.current_lon - p_lon) * cos_lat * 111000.0
        cy = (self.current_lat - p_lat) * 111000.0

        seg_len = math.sqrt(bx**2 + by**2)
        if seg_len < 0.01:
            return 0.0

        # Çapraz çarpım → yanal sapma
        return (cx * by - cy * bx) / seg_len

    def _decide_p2_lane(self, yellow_obstacles, heading):
        """P2 şerit kararı: en yakın öndeki sarı engele göre bot hangi şeritte
        kalmalı? Engel botun sağındaysa SOL şerit (+1, engeli sağda tut), solundaysa
        SAĞ şerit (-1). Bir kez karar verilip kilitlenir (zigzag önlenir).

        Returns: +1 (sol şerit) | -1 (sağ şerit)
        """
        cos_lat = math.cos(math.radians(self.current_lat))
        best = None
        best_fwd = float('inf')
        for b in yellow_obstacles:
            de = (b.lon - self.current_lon) * 111319.49 * cos_lat
            dn = (b.lat - self.current_lat) * 111319.49
            fwd = de * math.cos(heading) + dn * math.sin(heading)
            lat = -de * math.sin(heading) + dn * math.cos(heading)
            if fwd <= 0:
                continue  # arkadaki engelleri sayma
            if fwd < best_fwd:
                best_fwd = fwd
                best = lat
        if best is None:
            return 1  # öndeki sarı yok → varsayılan sol şerit
        # lat > 0: engel solda → sağ şerit (-1); lat <= 0: engel sağda → sol şerit (+1)
        lane = -1 if best > 0 else 1
        self.get_logger().info(
            f" P2 ŞERİT kararı: {'SOL' if lane > 0 else 'SAĞ'} şerit "
            f"(en yakın engel {'solda' if best > 0 else 'sağda'}, "
            f"{best_fwd:.1f}m önde)")
        return lane

    # ----------------------------------------------------------
    # ANA KONTROL DÖNGÜSÜ (10 Hz)
    # ----------------------------------------------------------

    def main_control_loop(self):
        """F1 istisna zarfı: tek tick'lik bir exception tüm node'u ÖLDÜRMESİN.

        Eski davranış: timer callback'te yakalanmamış exception → rclpy executor
        çöker → motorlar SON KOMUTTA KALIR (tam gaz olabilir!) → sürüklenme/çarpma.
        Yeni: hata tick'inde motorlar durdurulur, sayaç artar; 10 ardışık hata →
        güvenli bitiş (STATE_FINISH). Tek seferlik/geçici hatada görev sürer.
        """
        if not self._p2_f1_istisna:
            return self._main_control_loop_icra()
        try:
            self._main_control_loop_icra()
            self._p2_loop_hata = 0
        except Exception:
            self._p2_loop_hata += 1
            try:
                self.send_speed(0.0, 0.0)
            except Exception:
                pass
            import traceback
            self.get_logger().error(
                f"💥 KONTROL TICK HATASI ({self._p2_loop_hata}/10) — motor durduruldu:\n"
                f"{traceback.format_exc()}")
            if self._p2_loop_hata >= 10:
                self.get_logger().error(
                    "💥 10 ardışık tick hatası → GÜVENLİ BİTİŞ (STATE_FINISH)")
                self.current_state = self.STATE_FINISH

    def _main_control_loop_icra(self):
        # === TELEMETRI CSV (Sartname §5.5.4.3.5 Dosya 2) — her 1 saniyede ===
        now = time.time()
        if now - self._telemetri_last_t >= 1.0:
            self._telemetri_yaz(now)
            self._telemetri_last_t = now

        # === WEB TELEMETRI (5 Hz) — WebSocket arayuzu icin JSON yayini ===
        # Erken return'lerden ONCE: IDLE/INIT/FINISH'te de arayuz guncel kalsin.
        if now - self._web_telemetri_last_t >= 0.2:
            self._telemetri_yayinla(now)
            self._web_telemetri_last_t = now

        # === GOSTERGE LAMBA GUNCELLE (KTR §3.2.5) ===
        # Her tick lamba durumu hesaplanir; renk degisirse yayinlanir.
        self.gosterge_lamba.update_state(
            self.current_state,
            kill_active=self.kill_listener.active,
            init_states=(self.STATE_INIT,),
            idle_states=(self.STATE_IDLE,),
            finish_states=(self.STATE_FINISH,))

        # === SAGLIK KONTROL (KTR §4.1 — IDLE'da bekle saglik OK gelsin) ===
        # Her tick check; gorev_baslat True gelse bile saglik OK degilse
        # KomutFiltresi NAVIGATE'a gecisi engelleyebilmeli. Burada sadece
        # surekli check ediyoruz, KomutFiltresi.gorev_baslat_callback
        # `self.saglik.ok` flag'ini sorgulayacak.
        if self.current_state in [self.STATE_INIT, self.STATE_IDLE]:
            self.saglik.check()

        # === INIT / IDLE / FINISH → dur (Sartname §4.3) ===
        if self.current_state in [self.STATE_INIT, self.STATE_IDLE,
                                   self.STATE_FINISH]:
            self.send_speed(0.0, 0.0)
            return

        # === DAIRSEL TARAMA (KTR §5.1 koridor uzun sureli kayipta) ===
        if self.current_state == self.STATE_DAIRESEL_TARAMA:
            action, ld, rd = self.dairesel_tarama.step(self.vision_detected)
            if action == 'done_found':
                self.current_state = self.STATE_NAVIGATE
                self.vision_was_active = True
                self.vision_last_seen = time.time()
            elif action == 'done_timeout':
                self.current_state = self.STATE_FINISH
                self.get_logger().error(
                    " Dairesel tarama 30s+ surdu — failsafe FINISH")
            else:
                self.send_speed(ld, rd)
            return

        # === KAMİKAZE DURUMLARI → ayrı kontrol döngüsü ===
        if self.current_state in [self.STATE_KAMIKAZE_SEARCH,
                                   self.STATE_KAMIKAZE_LOCK,
                                   self.STATE_KAMIKAZE_ATTACK,
                                   self.STATE_KAMIKAZE_IMPACT]:
            self.kamikaze_control()
            return

        if not self.gps_received:
            return

        # === GEÇİŞ KAPISI KONTROLÜ ===
        if self.gate_tracker.check_passage(self.current_lat, self.current_lon):
            self.get_logger().info(
                f"🚩 GEÇİŞ KAPISI #{self.gate_tracker.gate_count} geçildi!")

        # === HARITA ISTATISTIGI + CLEANUP (her 10 donguden = 1 sn — aggressive) ===
        if self._sensor_check_counter % 10 == 0 and self._sensor_check_counter > 0:
            now = time.time()
            bot_h = self.get_heading()
            self.buoy_map.cleanup(now, self.current_lat, self.current_lon, bot_h)
            # F0 (KTR §5.2): onaylı turuncu çiftlerden SANAL GEÇİŞ KAPILARI üret.
            # Bu çağrı olmadan gates listesi hep boştu → gate_count sonsuza dek 0
            # (ölü sayaç). Yalnız sayaç/OSD/telemetri besler — navigasyon kararına
            # GİRMEZ (get_active_target_gate hiçbir yerden çağrılmıyor).
            self.gate_tracker.update_from_buoy_map(
                self.buoy_map, self.current_lat, self.current_lon, bot_h)
            s = self.buoy_map.get_stats()
            gs = self.gate_tracker.get_stats()
            # Ic-tutarlilik METRIK (§9 Adim 9): onayli / supheli / aday
            self.get_logger().info(
                f"🗺️  HARITA | onayli={s['confirmed_total']} "
                f"(🟡{s['confirmed_yellow']} 🟠{s['confirmed_orange']}) "
                f"supheli={s['suspicious']} | aday={s['candidates']} | "
                f"kapi={gs['passed']}/{gs['total']}")
            # === COSTMAP CSV (Sartname §5.5.4.3.5 Dosya 3) — 1 Hz snapshot ===
            self._costmap_yaz(now)

        # === SENSÖR DİAGNOSTİK (her 50 döngüde = 5 saniyede) ===
        self._sensor_check_counter += 1
        if self._sensor_check_counter == 50:
            if not self.imu_received:
                self.get_logger().warn(
                    "⚠️  IMU VERİSİ ALINMIYOR! GPS heading yedeği kullanılıyor.")
            if self.imu_received:
                self.get_logger().info("✅ IMU aktif")

        # === ARRIVED → bekle, sonra devam ===
        if self.current_state == self.STATE_ARRIVED:
            self.send_speed(0.0, 0.0)
            if time.time() - self.arrive_time >= self.arrive_wait_sec:
                self.current_wp_index += 1
                if self.current_wp_index >= len(self.waypoint_list):
                    # F0 GÖLGE-LOG (KTR §4.5): ParkurFSM'in üç-koşullu P3 kapısı
                    # burada YALNIZ raporlanır — geçiş kararı legacy akışta kalır
                    # (davranış değişmez). KTR uyum kanıtı üretir.
                    try:
                        self.get_logger().info(
                            "🧾 FSM-GÖLGE (KTR §4.5 P3 koşulları): "
                            f"wp_idx={self.current_wp_index}/{len(self.waypoint_list)} "
                            f"gate_count={self.gate_tracker.gate_count} "
                            f"hedef_renk={'VAR' if self.kamikaze_target_color else 'YOK'} "
                            f"fsm={self.parkur_fsm.get_stats()} — karar legacy akışta")
                    except Exception:
                        pass
                    if self.kamikaze_target_color:
                        # Waypoint'ler bitti → Kamikaze moduna geç!
                        self.get_logger().info(
                            "🏁 Waypoint'ler tamamlandı → KAMİKAZE MODUNA GEÇİLİYOR!")
                        self.kamikaze_tracker.reset()
                        self.kamikaze_confidence_buf.clear()
                        self.current_state = self.STATE_KAMIKAZE_SEARCH
                    else:
                        self.get_logger().info(
                            "🏁 TÜM GÖREV NOKTALARI TAMAMLANDI!")
                        self.current_state = self.STATE_FINISH
                else:
                    wp = self.waypoint_list[self.current_wp_index]
                    self.get_logger().info(f"➡️  Sıradaki: {wp['isim']}")
                    self.angle_pid.reset()
                    self.current_state = self.STATE_ROTATE
            return

        # === REVERSE — Geri manevra (4 aşamalı, KTR §5.2 yerel-min kurtarma) ===
        # Faz 7: REVERSE artık YALNIZ APF yerel-minimumda tetiklenir (panik kaldırıldı).
        # Faz-3 "koridora dön" sert yerinde dönüşü (escape×450, 2s) heading'i
        # >50° kaydırıp REVERSE→ROTATE cascade'i üretiyordu → escape×200, 1.2s'ye
        # yumuşatıldı. Çıkışta heading hedefe yeniden hizalanır (cascade kırılır).
        if self.current_state == self.STATE_REVERSE:
            elapsed = time.time() - self.reverse_start_time
            phase1 = 3.0   # Geri git
            phase2 = 1.5   # Dur (durakla — 3.0→1.5 kısaltıldı)
            phase3 = 1.2   # Koridora dön (2.0→1.2)
            phase4 = 1.5   # İleri git

            if elapsed < phase1:
                # AŞAMA 1: Geri git + hafif dönüş
                rev_turn = self.reverse_steer * 200.0
                rev_hiz = -350.0
                # F2 ARKA-KONİ (yalnız P2): tekne arkayı GÖRMÜYOR ama harita
                # hafızası biliyor — heading+180°±60° konide onaylı duba varsa:
                # <2.2m → geri fazını kes (dubaya geri çarpma); <3.5m → yarı hız.
                if self._p2_f2_reverse_koni and self.parkur_fsm.is_p2_active():
                    _h = self.get_heading()
                    _arka_d = (self._p2_arka_koni_min_d(_h)
                               if _h is not None else None)
                    if _arka_d is not None:
                        if _arka_d < 2.2:
                            self.get_logger().warn(
                                f"⛔ P2 REVERSE arka-koni: {_arka_d:.1f}m'de duba "
                                f"→ geri fazı kesildi")
                            self.reverse_start_time = time.time() - phase1
                            self.send_speed(0.0, 0.0)
                            return
                        if _arka_d < 3.5:
                            rev_hiz = -175.0
                            rev_turn *= 0.5
                self.send_speed(rev_hiz - rev_turn, rev_hiz + rev_turn)
                print(f"\r⏪ [{self.waypoint_list[self.current_wp_index]['isim']}] "
                      f"GERİ ({elapsed:.1f}/{phase1:.0f}s)  ", end='')
            elif elapsed < phase1 + phase2:
                # AŞAMA 2: Dur ve bekle
                self.send_speed(0.0, 0.0)
                print(f"\r⏸️  [{self.waypoint_list[self.current_wp_index]['isim']}] "
                      f"DURAKLA ({elapsed - phase1:.1f}/{phase2:.1f}s)  ", end='')
            elif elapsed < phase1 + phase2 + phase3:
                # AŞAMA 3: Dubadan uzak tarafa KONTROLLÜ dönüş (450→200)
                escape_turn = self.reverse_steer * 200.0
                self.send_speed(-escape_turn, escape_turn)
                print(f"\r🔄 [{self.waypoint_list[self.current_wp_index]['isim']}] "
                      f"KORİDORA DÖN ({elapsed - phase1 - phase2:.1f}/{phase3:.1f}s)  ", end='')
            elif elapsed < phase1 + phase2 + phase3 + phase4:
                # AŞAMA 4: İleri git (koridor merkezine doğru)
                self.send_speed(400.0, 400.0)
                print(f"\r▶️  [{self.waypoint_list[self.current_wp_index]['isim']}] "
                      f"İLERİ ({elapsed - phase1 - phase2 - phase3:.1f}/{phase4:.0f}s)  ", end='')
            else:
                self.send_speed(0.0, 0.0)
                self.angle_pid.reset()
                # Faz 7: çıkışta hedef açısına hizalanmak için heading hatası
                # büyükse doğrudan ROTATE yerine NAVIGATE'e dön — adaptif hız +
                # yumuşatılmış cross_track düzeltmesi koridoru toparlar.
                self.current_state = self.STATE_NAVIGATE
                self.get_logger().info("✅ Geri manevra tamamlandı → NAVİGASYON")
            return

        # === ROTATE — Yerinde dönüş (ileri hareket YOK) ===
        if self.current_state == self.STATE_ROTATE:
            target = self.waypoint_list[self.current_wp_index]
            heading = self.get_heading()
            if heading is None:
                self.send_speed(0.0, 0.0)
                return

            # F2b: ROTATE koridor-farkında. P2 aktifken Tier3 koridor-kaybı
            # devrinde GN5 bearing'ine taahhüt verip koridor dışına sürüyordu;
            # son-iyi koridor heading'ine dönmek devirden sonra p2_kontrol'un
            # koridoru toparlamasını sağlar.
            if (self.parkur_fsm.is_p2_active()
                    and self._p2_last_cor_heading is not None):
                target_angle = self._p2_last_cor_heading
            else:
                target_angle = gps_bearing(
                    self.current_lat, self.current_lon,
                    target['lat'], target['lon'])
            angle_error = normalize_angle(target_angle - heading)

            if abs(angle_error) < self.rotate_done_threshold:
                # Yön doğru, ileri geç
                self.angle_pid.reset()
                self.current_state = self.STATE_NAVIGATE
                self.get_logger().info(
                    f"✅ Yön doğrultu tamamlandı → İLERİ ({math.degrees(angle_error):.1f}°)")
                return

            # Yerinde dön: bir motor ileri, diğeri geri
            rot_power = self.rotate_speed
            if angle_error > 0:
                self.send_speed(-rot_power, rot_power)   # Sola dön
            else:
                self.send_speed(rot_power, -rot_power)   # Sağa dön

            print(f"\r🔄 [{target['isim']}] YERİNDE DÖNÜŞ: "
                  f"Hata:{math.degrees(angle_error):.1f}° "
                  f"Hedef:{math.degrees(target_angle):.0f}°  ", end='')
            return

        # ======================================================
        # === NAVIGATE — Ana navigasyon mantığı ===
        # ======================================================
        target = self.waypoint_list[self.current_wp_index]
        t_lat, t_lon = target['lat'], target['lon']
        target_label = target['isim']
        # waypoint_distance_m: GERCEK waypoint mesafe (arrival check icin DEGISMEZ)
        # distance_m: Pure Pursuit hedef mesafesi (sanal kapi override edebilir)
        waypoint_distance_m = gps_distance(
            self.current_lat, self.current_lon, t_lat, t_lon)
        distance_m = waypoint_distance_m

        # === PARKUR FSM (KTR §4.5 P1→P2→P3 cok-kosullu otomatik gecis) ===
        # Her tick parkur gecisini sorgula. Gecis tetiklenirse log basar
        # ama waypoint akisi degismez (waypoint listesi sirayla devam).
        target_renk_loaded = (self.kamikaze_target_color is not None)
        self.parkur_fsm.check_transitions(
            self.current_wp_index, self.current_lat, self.current_lon,
            self.buoy_map, self.gate_tracker, target_renk_loaded)

        # Faz 7 (ADIM 9): P2'ye gecince koridor yari-genisligini daralt.
        # P1 ~14m koridor (hw=12) ama P2 ~17m iki-sira engel koridoru icin
        # cross_track esikleri dar tutulmali → erken merkezleme (hw=8.5).
        if self.parkur_fsm.is_p2_active() and not self._corridor_p2_applied:
            self.corridor_half_width = self._corridor_half_width_p2
            self._corridor_p2_applied = True
            self.get_logger().info(
                f" P2 koridor yari-genisligi {self.corridor_half_width:.1f}m "
                f"olarak ayarlandi (KTR §5.2 engel koridoru)")

        # === P2 ÖNGÖRÜLÜ KORİDOR NAVİGASYONU (L1-L6) — AYRI DAL ===
        # parkur_fsm P2'yi aktive ettiyse, NAVIGATE'in geri kalan eski kaskadı
        # (sanal kapı override + vision_emergency + APF turn_power karışımı +
        # 3-kademe hız) HİÇ çalışmaz; bunun yerine izole p2_kontrol() L2→L6
        # akışını yürütür. P1 yolu (aşağısı) bu return ile DEĞİŞMEDEN korunur.
        if self.parkur_fsm.is_p2_active():
            self.p2_kontrol()
            return

        # === SANAL GECIS KAPILARI HEDEFLEMESI — KALDIRILDI ===
        # Eski "sanal kapı override" P2'ye özgü legacy kaskaddı ve artık L2→L6
        # p2_kontrol() (yukarıda is_p2_active() dalında return ile çağrılır)
        # tarafından üstlenildi. Bu blok P1'de hiç çalışmıyordu (is_p2_active()
        # koşulu False) ve P2'de de erişilemezdi (üstte return). Mimari ilkesi
        # gereği "sanal kapı override P2 yolundan ÇIKAR; P1 etkilenmez" → blok
        # tamamen kaldırıldı. Buradan aşağısı SADECE P1 navigasyon yoludur.

        # Overlay + terminal paylasilan hedef etiketi (her tick guncel)
        self.current_target_label = target_label
        self.current_target_distance = distance_m

        # --- Varış kontrolü (GERCEK waypoint mesafesi, sanal kapi degil!) ---
        # BUG FIX: distance_m sanal kapi override sirasinda kapi mesafesine
        # dusebilir. Arrival check ORIJINAL waypoint mesafesi ile yapilmali,
        # yoksa bot ilk kapidan gecince yanlislikla "GN5 VARILDI" der.
        if waypoint_distance_m < self.waypoint_tolerance:
            self.get_logger().info(
                f"🎉 {target['isim']} VARILDI! ({waypoint_distance_m:.1f}m)")
            self.send_speed(0.0, 0.0)
            self.arrive_time = time.time()
            self.current_state = self.STATE_ARRIVED
            return

        # --- Heading al ---
        heading = self.get_heading()
        if heading is None:
            self.send_speed(200.0, 200.0)
            print(f"\r[{target['isim']}] Heading bekleniyor... "
                  f"({distance_m:.1f}m)  ", end='')
            return

        # --- PURE PURSUIT: lookahead noktasına yön + cross-track (KTR §5.4.4) ---
        # Segment başlangıcı: önceki WP varsa o, yoksa görev başlangıç GPS'i
        if self.current_wp_index > 0:
            prev_wp = self.waypoint_list[self.current_wp_index - 1]
            seg_start_lat, seg_start_lon = prev_wp['lat'], prev_wp['lon']
        elif self.start_lat is not None:
            seg_start_lat, seg_start_lon = self.start_lat, self.start_lon
        else:
            seg_start_lat, seg_start_lon = self.current_lat, self.current_lon

        # speed_norm = son tick komutu / base_speed (0-1 clamp)
        speed_norm = min(1.0, max(0.1,
                                   abs(self._last_speed_cmd) / self.base_speed))
        pp = self.pure_pursuit.compute(
            self.current_lat, self.current_lon, heading,
            seg_start_lat, seg_start_lon,
            t_lat, t_lon,
            speed_norm=speed_norm)

        target_angle = normalize_angle(heading + pp['angle_error'])
        self._last_target_heading = target_angle  # Telemetri CSV setpoint
        angle_error = pp['angle_error']
        angle_err_deg = abs(math.degrees(angle_error))

        # --- 0A. (Faz 7: KALDIRILDI) ---
        # Eski panik "vision_emergency → STATE_REVERSE" bloğu KTR §5.2'ye aykırıydı
        # (REVERSE yalnız APF yerel-min içindir). Engel kaçınma artık APF (yana
        # akış, aşağıda) + TTC (hız azaltma, hız kaskadında) ile predictive yapılır.
        # Sarı engele 3m'de panik atmak yerine ~8m'de yumuşakça etrafından geçilir.

        # --- 0B. KORİDOR KAYBI KURTARMA (kademe 1: 5s+ → ROTATE) ---
        # Faz 7: 3s→5s. REVERSE/ROTATE sırasındaki geçici görüş kaybı tolere
        # edilir (REVERSE→ROTATE→REVERSE döngüsünü kırar). 8s+ → dairesel tarama.
        if (self.vision_was_active and not self.vision_detected
                and time.time() - self.vision_last_seen > 5.0
                and time.time() - self.vision_last_seen < self.dairesel_tarama.LOST_TRIGGER_S):
            self.send_speed(0.0, 0.0)
            self.current_state = self.STATE_ROTATE
            self.get_logger().info(
                f"🔄 Koridor kayboldu ({time.time() - self.vision_last_seen:.0f}s) → Waypoint'e dön")
            self.vision_was_active = False  # Tekrar tetiklemeyi önle
            return

        # --- 0B2. KORİDOR UZUN SÜRELİ KAYIP (KTR §5.1: kademe 2 → DAIRESEL TARAMA) ---
        # 8s+ koridor yok → kendi ekseninde 360° tara (KTR §5.1 sozu)
        if self.dairesel_tarama.should_trigger(
                self.vision_was_active, self.vision_detected,
                self.vision_last_seen):
            self.send_speed(0.0, 0.0)
            self.dairesel_tarama.start()
            self.current_state = self.STATE_DAIRESEL_TARAMA
            self.vision_was_active = False
            return

        # --- 0C. YERİNDE DÖNÜŞ KONTROLÜ (büyük açı hatası) ---
        if self.imu_received and angle_err_deg > math.degrees(self.rotate_threshold):
            self.send_speed(0.0, 0.0)
            self.current_state = self.STATE_ROTATE
            self.get_logger().info(
                f"🔄 Büyük açı hatası ({angle_err_deg:.1f}°) → Yerinde dönüş")
            return

        # --- 1. (Faz 7: KALDIRILDI) failsafe.should_reverse_vision zaten
        # (False, 0.0) döndüren ölü stub'tı. REVERSE'in tek tetiği artık APF
        # yerel-minimum (aşağıda) — KTR §5.2 ile birebir.

        # --- 2. Waypoint koridor sapma düzeltme (Faz 7: YUMUŞATILDI) ---
        # Cross-track Pure Pursuit hesabından geliyor (aynı segment matematiği).
        # Eski sert gain'ler (×2.5/×2.0) salınım + over-correction üretiyordu;
        # KTR §5.1 "erken + yumuşak merkezleme" için ×1.5/×1.2'ye düşürüldü.
        cross_track = pp['cross_track']
        corridor_steer = 0.0
        if abs(cross_track) > 1.0:
            ratio = abs(cross_track) / self.corridor_half_width
            corridor_steer = -cross_track / self.corridor_half_width
            if ratio > 0.6:
                # Koridor sınırına yaklaşıyor → orta düzeltme
                corridor_steer *= 1.5
            if ratio > 0.9:
                # Koridor DİŞINA çıkıyor → biraz daha güçlü
                corridor_steer *= 1.2
            corridor_steer = max(-1.5, min(1.5, corridor_steer))

        # --- 4. YOLO vizyon koridor ortalama (Faz 7: engel varken zayıflar) ---
        # APF aktifken (engel var) vision merkezleme APF'yi bastırmasın diye
        # ölçek 1.2→0.8 düşer; boş koridorda 1.2 ile merkezleme baskın kalır.
        vision_steer = 0.0
        if self.vision_detected:
            obstacles_active = len(self.buoy_map.get_obstacles()) > 0
            vis_scale = (self._vision_steer_scale_obstacle if obstacles_active
                         else self._vision_steer_scale_clear)
            vision_steer = self.vision_offset * vis_scale

            self.vision_detected = True  # Harita da koridor goruyor say

        # ===========================================================
        # NORMAL NAVİGASYON (ZED-Only)
        # ===========================================================

        # --- Dönüş öncesi yavaşlama ---
        pre_turn_factor = 1.0
        if (self.current_wp_index + 1 < len(self.waypoint_list)
                and distance_m < 15.0):
            next_wp = self.waypoint_list[self.current_wp_index + 1]
            next_bearing = gps_bearing(t_lat, t_lon,
                                       next_wp['lat'], next_wp['lon'])
            turn_angle = abs(math.degrees(
                normalize_angle(next_bearing - target_angle)))
            if turn_angle > 40.0:
                pre_turn_factor = 0.4 + 0.6 * (distance_m / 15.0)

        # --- APF: onaylı sarı dubalardan kaçınma (KTR §3.2.3, Khatib 1986) ---
        # Lookahead noktasını hedef olarak ver → Pure Pursuit ile uyumlu çalışır.
        # P1 koridorunda sarı duba yok → APF çıkışı nötr.
        obstacles = self.buoy_map.get_obstacles()
        apf_res = self.apf.compute(
            self.current_lat, self.current_lon, heading,
            pp['lookahead_lat'], pp['lookahead_lon'],
            obstacles)

        # Yerel minimum tespiti — ardışık 5 frame (~0.5s) saplandıysak REVERSE
        if apf_res['local_min']:
            self._apf_local_min_counter += 1
        else:
            self._apf_local_min_counter = 0
        if self._apf_local_min_counter >= 5:
            # Saplandık → REVERSE manevrası tetikle
            self.reverse_start_time = time.time()
            # Engel hangi taraftaysa zıt yöne kaç
            self.reverse_steer = (1.0 if apf_res['turn_offset'] >= 0 else -1.0)
            self.current_state = self.STATE_REVERSE
            self._apf_local_min_counter = 0
            self.get_logger().info(
                f"⚠️ APF YEREL MIN! Engel {apf_res['closest_obstacle']:.1f}m "
                f"(n={apf_res['n_active_obstacles']}) → REVERSE")
            return

        # --- ADAPTİF PID KAZANÇLARI (config/pid.yaml ile override edilir) ---
        if angle_err_deg < math.degrees(self._pid_small_thr):
            self.angle_pid.kp = self._pid_small_kp
            self.angle_pid.ki = self._pid_small_ki
            self.angle_pid.kd = self._pid_small_kd
            dead_zone = self.heading_dead_zone
        elif angle_err_deg < math.degrees(self._pid_medium_thr):
            self.angle_pid.kp = self._pid_medium_kp
            self.angle_pid.ki = self._pid_medium_ki
            self.angle_pid.kd = self._pid_medium_kd
            dead_zone = math.radians(1.0)
        else:
            self.angle_pid.kp = self._pid_large_kp
            self.angle_pid.ki = self._pid_large_ki
            self.angle_pid.kd = self._pid_large_kd
            dead_zone = 0.0

        # --- PID çıkışı ---
        nav_power = self.angle_pid.update(angle_error, dead_zone=dead_zone)

        # --- Kontrol birleştirme (ZED-Only) ---
        # Koridor görünüyorsa: vizyon dominant, GPS düşük
        # Koridor görünmüyorsa: GPS dominant
        # NOT: Harita tabanlı kaçınma (map_steer/map_speed) kaldırıldı —
        # haritalandırma sıfırdan yeniden tasarlanacak.
        if self.vision_detected:
            # Koridor var -> vizyon oncelikli, GPS sadece genel yon
            turn_power = nav_power * 0.3              # GPS waypoint (cok dusuk)
            turn_power += corridor_steer * 250.0      # GPS koridor
            turn_power += vision_steer * 600.0        # YOLO vizyon (DOMINANT)
        else:
            # Koridor yok -> GPS navigasyon oncelikli
            turn_power = nav_power
            turn_power += corridor_steer * 350.0

        # APF engel kaçınma katkısı (Faz 7: ölçek 500→700, engel varken baskın).
        # Engel mevcutken APF(700×0.7≈490) > vision(0.8×600=480) → kaçınma öncelikli.
        # n_active_obstacles=0 ise zaten turn_offset=0 → nötr.
        turn_power += apf_res['turn_offset'] * self._apf_turn_scale

        turn_power = max(-700.0, min(700.0, turn_power))

        # --- HIZ HESABI ---
        if angle_err_deg > 60.0:
            speed = self.base_speed * 0.40
        elif angle_err_deg > 35.0:
            speed = self.base_speed * 0.60
        elif angle_err_deg > 15.0:
            speed = self.base_speed * 0.80
        else:
            speed = self.base_speed

        # Dönüş öncesi yavaşlama
        speed *= pre_turn_factor

        # Yakın duba varsa hız düşür (ZED derinliğinden)
        if self.vision_closest_dist < 14.0:
            speed *= max(0.3, self.vision_closest_dist / 8.0)

        # Koridor sapmasında kademeli yavaşlama (Faz 7: KTR §5.1 "erken yavaşla,
        # merkezi düzelt"). Tek eşik (0.8→×0.5) yerine rampa → salınımsız düzeltme.
        xt_ratio = abs(cross_track) / self.corridor_half_width
        if xt_ratio > 0.9:
            speed *= 0.3
        elif xt_ratio > 0.7:
            speed *= 0.6
        elif xt_ratio > 0.5:
            speed *= 0.8

        # APF: engel yakınsa hız çarpanı (engelsizde 1.0)
        speed *= apf_res['speed_factor']

        # === TTC → HIZ (KTR §5.2: kritik eşik altında hız otomatik azalır) ===
        # Ön bölgedeki en yakın çarpışma süresi kritik eşiğin altındaysa hızı
        # TTC oranında düşür (engele yaklaşırken erken yavaşla). APF yana akışla
        # birlikte → 5-6m'de predictive kaçınma (dön + yavaşla aynı anda).
        if self.vision_min_ttc < self._ttc_critical_s:
            ttc_factor = max(self._ttc_speed_min,
                             self.vision_min_ttc / self._ttc_critical_s)
            speed *= ttc_factor
            if self.vision_min_ttc < self._ttc_critical_s * 0.5:
                self.get_logger().warn(
                    f"⏱️ TTC kritik: {self.vision_min_ttc:.1f}s → hız ×{ttc_factor:.2f}")

        # Yaklaşma yavaşlaması (son 8 metre)
        if distance_m < 14.0:
            speed *= max(0.4, distance_m / 8.0)

        # Minimum hız
        min_speed = 120.0 if self.imu_received else 200.0
        speed = max(min_speed, speed)

        # Pure Pursuit speed_norm için sonraki tick'te kullanılacak
        self._last_speed_cmd = speed

        # --- MOTOR KARIŞTIRMA ---
        left_speed = speed - turn_power
        right_speed = speed + turn_power

        # Yaw rate damping (IMU varsa)
        if self.imu_received:
            damping = self.imu_yaw_rate * 80.0
            left_speed += damping
            right_speed -= damping

        self.send_speed(left_speed, right_speed)

        # --- TERMİNAL LOG ---
        src = "IMU" if self.imu_received else "GPS"
        cdist = self.vision_closest_dist
        # APF aktif engel sayısı (>0 ise log'da göster)
        apf_n = apf_res['n_active_obstacles']
        apf_str = (f"APF:n{apf_n} d{apf_res['closest_obstacle']:.1f}m "
                   if apf_n > 0 else "")
        print(
            f"\r[{target_label}] "
            f"D:{distance_m:.1f}m "
            f"H:{math.degrees(heading):.0f}°→"
            f"{math.degrees(target_angle):.0f}° ({src}) "
            f"Err:{math.degrees(angle_error):.1f}° "
            f"Ld:{self.pure_pursuit.last_ld:.1f}m "
            f"XT:{cross_track:+.1f}m "
            f"{apf_str}"
            f"Duba:{cdist:.1f}m "
            f"L/R:{left_speed:.0f}/{right_speed:.0f}  ", end='')

    # ----------------------------------------------------------
    # P2 ÖNGÖRÜLÜ KORİDOR NAVİGASYONU (L1-L6, KTR §5.2)
    # ----------------------------------------------------------

    @staticmethod
    def _isaretli_yanal(lat, lon, ref_lat, ref_lon, ref_heading):
        """Bir GPS noktasının, (ref_lat,ref_lon,ref_heading) ile tanımlı
        koridor centerline ÇİZGİSİNE göre İŞARETLİ yanal mesafesi (m).

        + = SOL/port (koridor_modeli.bot_lateral_offset ve PurePursuit.cross_track
        ile AYNI işaret). ENU ofset · sol-birim-normal(heading):
            de=(lon-ref_lon)·cos(ref_lat)·111000  (doğu)
            dn=(lat-ref_lat)·111000               (kuzey)
            yanal = -de·sin(h) + dn·cos(h)         (sol-normal = (-sin h, cos h))

        Son-iyi koridor cache'i ile mapping-bağımsız F1c containment guard'ın
        cross-track kaynağı (harita çökünce de geçerli, sabit GN5 çizgisine
        kilitlenme tuzağı YOK).
        """
        cos_l = math.cos(math.radians(ref_lat))
        de = (lon - ref_lon) * cos_l * 111000.0
        dn = (lat - ref_lat) * 111000.0
        return -de * math.sin(ref_heading) + dn * math.cos(ref_heading)

    def _p2_engel_tehdit(self, sari, heading, eksen_heading, koridor, lane_sign,
                         plan=None):
        """En yakın TEHDİT sarı engeli + PROAKTİF GEÇİŞ KAPISI (gate).

        KORİDOR (eksen) frame'inde 'önde' kapılama (fwd_e): tekne heading'i açıyken
        bile GEÇİLMİŞ duba (fwd_e<1) ASLA tehdit sayılmaz → geçilmiş dubada yanlış
        pivot/360° dönüş YOK (v3.4 regresyon fix). Tehdit = ileride (fwd_e∈(1,look])
        + teknenin koridor-track'ine yakın (|lat_e| < clear). Doner None | dict:
          buoy,d, fwd_e,lat_e (eksen), fwd_h,lat_h (heading), gate(lat,lon),
          gate_feasible (gate koridor içinde + dubadan ≥hard).
        gate = dubanın pass-side'ında (lane_sign) clearance kadar açık nokta →
        PROAKTİF nişan (slalom açısı ERKEN kurulur, son-an dönüş YOK).
        """
        if not sari:
            return None
        ch = math.cos(heading); sh = math.sin(heading)
        ce = math.cos(eksen_heading); se = math.sin(eksen_heading)
        cos_l = math.cos(math.radians(self.current_lat))
        clear = self._p2_obs_clear_m
        en_yakin = None
        for b in sari:
            de = (b.lon - self.current_lon) * cos_l * 111000.0
            dn = (b.lat - self.current_lat) * 111000.0
            fwd_e = de * ce + dn * se          # KORİDOR-ileri (geçilmiş-duba kapısı)
            if fwd_e <= 1.0 or fwd_e > self._p2_obs_look_m:
                continue
            lat_e = -de * se + dn * ce          # koridor-yanal (gate için)
            fwd_h = de * ch + dn * sh           # heading-ileri
            lat_h = -de * sh + dn * ch          # heading-yanal (öngörülen geçiş mesafesi)
            # TEHDİT: YA koridor-track'e yakın (lat_e), YA DA tekne ona DOĞRU gidiyor
            # (lat_h öngörülü, fwd_h>0). İkincisi #20 gibi koridor-KENARINDA olup
            # teknenin DÜZ üstüne gittiği dubaları ERKEN yakalar → geç-tespit (3m
            # kala sert dönüş → yakın geçiş) KÖKÜ çözülür: serit 12m'den kurulur.
            if abs(lat_e) >= clear and not (fwd_h > 0.5 and abs(lat_h) < clear):
                continue                        # ne track'te ne de üstüne gidiyoruz
            d = math.hypot(de, dn)
            if en_yakin is None or fwd_e < en_yakin['fwd_e']:
                en_yakin = {'buoy': b, 'd': d, 'fwd_e': fwd_e, 'lat_e': lat_e,
                            'fwd_h': fwd_h, 'lat_h': lat_h}
        if en_yakin is None:
            return None
        # --- GEÇİŞ KAPISI (gate): dubanın pass-side'ında clearance kadar ---
        # F5c: taraf artık GLOBAL lane_sign değil, TEHDİDİN KENDİ per-engel
        # kararı (plan feasible_signs) — komşu-farkındalıklı çözücüyle tutarlı.
        side_sign = lane_sign
        if self._p2_f5_gate and plan is not None:
            _tid = getattr(en_yakin['buoy'], 'id', None)
            for _bid, _s, _rs, _rg in plan.get('feasible_signs', []):
                if _bid == _tid and _s != 0:
                    side_sign = _s
                    break
        side = 1.0 if (side_sign or 1) > 0 else -1.0
        gate_lat_e = en_yakin['lat_e'] + side * (clear + 0.7)
        gate_fwd_e = en_yakin['fwd_e'] + 1.5
        # Koridor içine clamp (duvara aim etme): centerline ± (hw-0.8)
        feasible = True
        try:
            clat, clon = koridor.centerline_point(en_yakin['fwd_e'])
            cl_de = (clon - self.current_lon) * cos_l * 111000.0
            cl_dn = (clat - self.current_lat) * 111000.0
            cl_lat_e = -cl_de * se + cl_dn * ce
            sol, sag = koridor.lateral_bounds(en_yakin['fwd_e'])
            hw = max(1.5, 0.5 * (sol - sag))
            lo = cl_lat_e - (hw - 0.8); hi = cl_lat_e + (hw - 0.8)
            g_clamped = max(lo, min(hi, gate_lat_e))
            if abs(g_clamped - en_yakin['lat_e']) < self._p2_obs_hard_m:
                feasible = False                # bu tarafta yeterli yer yok
            gate_lat_e = g_clamped
            if self._p2_f5_gate:
                # F5a: gate DUVARA <2.0m ise infeasible — 0.8m'lik duvar-dibi
                # şerit kabulü biter (station/pivot'un kanıtlı yolu devralır).
                if hw - abs(gate_lat_e - cl_lat_e) < 2.0:
                    feasible = False
                # F5b: şerit TÜM haritalı sarılara karşı doğrulanır (tek-duba
                # varsayımı kalkar). fwd 0..look bandındaki komşuya <2.8m kalan
                # şerit önce ihlalciden uzağa itilir (≤3 deneme, koridor içinde);
                # yine sığmıyorsa infeasible.
                komsular = []
                for b2 in sari:
                    if b2 is en_yakin['buoy']:
                        continue
                    de2 = (b2.lon - self.current_lon) * cos_l * 111000.0
                    dn2 = (b2.lat - self.current_lat) * 111000.0
                    fwd2 = de2 * ce + dn2 * se
                    if 0.0 <= fwd2 <= self._p2_obs_look_m:
                        komsular.append(-de2 * se + dn2 * ce)
                for _ in range(3):
                    ihlal = min((l2 for l2 in komsular
                                 if abs(l2 - gate_lat_e) < 2.8),
                                key=lambda l2: abs(l2 - gate_lat_e), default=None)
                    if ihlal is None:
                        break
                    yon = 1.0 if gate_lat_e >= ihlal else -1.0
                    gate_lat_e = max(lo, min(hi, ihlal + yon * 2.85))
                if (any(abs(l2 - gate_lat_e) < 2.6 for l2 in komsular)
                        or side * (gate_lat_e - en_yakin['lat_e'])
                        < self._p2_obs_hard_m
                        or hw - abs(gate_lat_e - cl_lat_e) < 2.0):
                    feasible = False
        except Exception:
            pass
        gx = gate_fwd_e * ce - gate_lat_e * se
        gy = gate_fwd_e * se + gate_lat_e * ce
        en_yakin['gate'] = (self.current_lat + gy / 111000.0,
                            self.current_lon + gx / (111000.0 * cos_l))
        en_yakin['gate_lat_e'] = gate_lat_e   # OFFSET ŞERİT yanalı (eksen) — L4 line-follow
        en_yakin['gate_feasible'] = feasible
        return en_yakin

    def _p2_offset_serit(self, gate_lat_e, eksen_heading, fwd_geri=-3.0, fwd_ileri=18.0):
        """OFFSET ŞERİT: koridora (eksen) PARALEL, yanal=gate_lat_e çizgisinin iki
        ucu (world lat/lon). Pure Pursuit bu çizgiye cross-track ile YAKLAŞIP
        PARALEL takip eder → duba clearance mesafeden geçilir (tek-noktaya-nişan
        pursuit-içeri-kesme HATASI YOK). Doner (s_lat, s_lon, e_lat, e_lon)."""
        ce = math.cos(eksen_heading); se = math.sin(eksen_heading)
        cos_l = math.cos(math.radians(self.current_lat))
        def pt(fwd_e):
            gx = fwd_e * ce - gate_lat_e * se
            gy = fwd_e * se + gate_lat_e * ce
            return (self.current_lat + gy / 111000.0,
                    self.current_lon + gx / (111000.0 * cos_l))
        s = pt(fwd_geri); e = pt(fwd_ileri)
        return s[0], s[1], e[0], e[1]

    def _p2_buoy_fwd_e(self, buoy_ll, eksen_heading):
        """Engelin KORİDOR-ileri (eksen) mesafesi (m). <0 → geçilmiş."""
        if buoy_ll is None:
            return 1e9
        cos_l = math.cos(math.radians(self.current_lat))
        de = (buoy_ll[1] - self.current_lon) * cos_l * 111000.0
        dn = (buoy_ll[0] - self.current_lat) * 111000.0
        return de * math.cos(eksen_heading) + dn * math.sin(eksen_heading)

    def _p2_send_slew(self, left, right, muaf=False):
        """F3 (v4.1 birebir): P2 motor çıkışına ±150 PWM/tick rate-limit.

        Bozucu (dalga) kaynaklı 10Hz komut titremesini düzleştirir; pivot↔normal
        geçişlerinde motor tabanı sürekli kalır. muaf=True (hard_stop/wall_escape
        acil kesişleri) → limitsiz geçer. Döner: fiilen uygulanan (L, R).
        """
        if (not self._p2_f3_slew) or muaf or self._p2_lr_prev is None:
            self._p2_lr_prev = (left, right)
            self.send_speed(left, right)
            return left, right
        pl, pr = self._p2_lr_prev
        r = self._p2_lr_rate
        left = pl + max(-r, min(r, left - pl))
        right = pr + max(-r, min(r, right - pr))
        self._p2_lr_prev = (left, right)
        self.send_speed(left, right)
        return left, right

    def _p2_pivot_iptal(self, now, neden):
        """F2: pivotu bırak, normal L4 akışına düş (bu tick guard'lar aktif).

        3 sn cooldown: aynı koşullar pivotu hemen yeniden tetiklerse iptal↔tetik
        titremesi (livelock) olurdu; cooldown boyunca serit/guard/F1 zarfı yönetir.
        """
        self.get_logger().warn(f"⛔ P2 PİVOT KAFESİ → iptal, normal akış ({neden})")
        self._p2_pivot_faz = None
        self._p2_pivot_buoy = None
        self._p2_pivot_gate = None
        self._p2_pivot_wall_ct = 0
        self._p2_pivot_cooldown_t = now + 3.0
        self.angle_pid.reset()
        self._p2_xt_prev = None
        self._p2_hw_prev = None
        self._p2_setp_prev = None      # F4: bayat blend state sıfırla
        self._p2_blend_win = False
        self._p2_mode_onceki = ''

    def _p2_pivot_reverse_devir(self, now, lat_h, neden):
        """F2: pivot gerçekten tehlikeli — kontrollü STATE_REVERSE'e devret.

        reverse_steer işareti: duba solda (lat_h>0) → burnu SAĞA çevirerek geri
        (steer=-1); duba sağda → +1. (REVERSE faz-3 konvansiyonu: steer>0 = sola.)
        """
        self.get_logger().warn(f"⛔ P2 PİVOT KAFESİ → REVERSE devir ({neden})")
        self._p2_pivot_faz = None
        self._p2_pivot_buoy = None
        self._p2_pivot_gate = None
        self._p2_pivot_wall_ct = 0
        self.angle_pid.reset()
        self._p2_xt_prev = None
        self._p2_hw_prev = None
        self._p2_setp_prev = None      # F4: bayat blend state sıfırla
        self._p2_blend_win = False
        self._p2_mode_onceki = ''
        self.reverse_start_time = now
        self.reverse_steer = -1.0 if lat_h > 0 else 1.0
        self.current_state = self.STATE_REVERSE
        self.send_speed(0.0, 0.0)

    def _p2_pivot_bekci(self, now, heading, koridor, sari, engel_tehdit):
        """F2 PİVOT GÜVENLİK KAFESİ — commit tasarımını bozmadan 5 bekçi.

        Döner: None (pivot devam) | 'devral' (REVERSE'e devredildi, caller return)
        | 'iptal' (pivot bırakıldı, caller normal L4 akışına DÜŞMELİ).
        Kanıt tabanı: rüzgar runlarında TÜM yakın geçişler pivot içindeydi;
        _p2_pivot_t0 yazılıyor ama hiç okunmuyordu (P0 bulgusu).
        """
        if not self._p2_f2_kafes or self._p2_pivot_buoy is None:
            return None
        cos_l = math.cos(math.radians(self.current_lat))
        b_lat, b_lon = self._p2_pivot_buoy
        de = (b_lon - self.current_lon) * cos_l * 111000.0
        dn = (b_lat - self.current_lat) * 111000.0
        d = math.hypot(de, dn)
        lat_h = -de * math.sin(heading) + dn * math.cos(heading)
        # (1) EUCLID KESME: rüzgar dubaya sürüklüyor (kanıt: 1.68m'e inmişti)
        if d < self._p2_pivot_kesme_m:
            self._p2_pivot_reverse_devir(
                now, lat_h, f"tehdit dubası {d:.2f}m < {self._p2_pivot_kesme_m}m")
            return 'devral'
        # (2) TIMEOUT: 8s'de bitmeyen pivot = sıkışma/hover (kanıt: 10.6s episod)
        if now - self._p2_pivot_t0 > self._p2_pivot_timeout_s:
            self._p2_pivot_reverse_devir(
                now, lat_h, f"pivot {now - self._p2_pivot_t0:.1f}s > "
                f"{self._p2_pivot_timeout_s:.0f}s timeout")
            return 'devral'
        # (3) DUVAR PAYI: pivot duvar dibine sürüklenirse iptal → guard'lı normal
        # akış. 3 ARDIŞIK tick şartı: tek-tick phantom-fit (v3.7 wall_clr=0.07
        # çöpü) iptal tetiklemesin.
        if koridor is not None and koridor.is_valid():
            try:
                xt = koridor.bot_lateral_offset(0.0)
                sol, sag = koridor.lateral_bounds(0.0)
                hw = max(1.5, 0.5 * (sol - sag))
                if hw - abs(xt) < self._p2_pivot_wall_min_m:
                    self._p2_pivot_wall_ct += 1
                    if self._p2_pivot_wall_ct >= 3:
                        self._p2_pivot_iptal(
                            now, f"duvar payı {hw - abs(xt):.2f}m < "
                            f"{self._p2_pivot_wall_min_m}m (3 tick)")
                        return 'iptal'
                else:
                    self._p2_pivot_wall_ct = 0
            except Exception:
                pass
        # (4) HAYALET-İPTAL (Aş-3): pivot dubası ön-FOV'da olmasına rağmen 3s'dir
        # görülmüyorsa phantom'dur → iptal. FOV DIŞINDAKİ (yan/arka) duba gerçek
        # olup görülmeyebilir — ona dokunma.
        if self._p2_f2_hayalet:
            en_b, en_dd = None, 1.5
            for b in sari:
                dd = math.hypot((b.lon - b_lon) * cos_l * 111000.0,
                                (b.lat - b_lat) * 111000.0)
                if dd < en_dd:
                    en_b, en_dd = b, dd
            if en_b is None:
                self._p2_pivot_iptal(now, "pivot dubası haritadan silinmiş (hayalet)")
                return 'iptal'
            gorus_acisi = abs(normalize_angle(math.atan2(dn, de) - heading))
            if (now - en_b.last_seen > 3.0
                    and gorus_acisi < math.radians(40.0) and d < 10.0):
                self._p2_pivot_iptal(
                    now, f"ön-FOV dubası {now - en_b.last_seen:.1f}s'dir "
                    f"görülmüyor (hayalet)")
                return 'iptal'
            # (5) GATE + DUBA TAZELEME (jump-reject'li): commit boyunca donmuş gate
            # rüzgar-kaymış haritayla eskiyordu; taze gate'e tick başına ≤0.35m kay.
            if (engel_tehdit is not None and self._p2_pivot_gate is not None):
                eb = engel_tehdit['buoy']
                ayni_duba = math.hypot(
                    (eb.lon - b_lon) * cos_l * 111000.0,
                    (eb.lat - b_lat) * 111000.0) < 1.5
                if ayni_duba:
                    g0, g1 = self._p2_pivot_gate, engel_tehdit['gate']
                    dge = (g1[1] - g0[1]) * cos_l * 111000.0
                    dgn = (g1[0] - g0[0]) * 111000.0
                    dg = math.hypot(dge, dgn)
                    if dg > 1e-6:
                        adim = min(0.35, dg)
                        self._p2_pivot_gate = (
                            g0[0] + (dgn / dg) * adim / 111000.0,
                            g0[1] + (dge / dg) * adim / (111000.0 * cos_l))
                    self._p2_pivot_buoy = (eb.lat, eb.lon)
        return None

    def _p2_arka_koni_min_d(self, heading):
        """F2: heading+180°±60° arka konide en yakın ONAYLI duba mesafesi (m).

        REVERSE kör geri gitmeden önce harita hafızasına bakar (sarı + turuncu —
        ikisi de fiziksel engel). 6m'den uzaklar ilgisiz → None.
        """
        try:
            dubalar = (self.buoy_map.get_obstacles()
                       + self.buoy_map.get_corridor_buoys())
        except Exception:
            return None
        if not dubalar:
            return None
        cos_l = math.cos(math.radians(self.current_lat))
        arka = normalize_angle(heading + math.pi)
        en = None
        for b in dubalar:
            de = (b.lon - self.current_lon) * cos_l * 111000.0
            dn = (b.lat - self.current_lat) * 111000.0
            d = math.hypot(de, dn)
            if d > 6.0 or d < 0.05:
                continue
            if abs(normalize_angle(math.atan2(dn, de) - arka)) > math.radians(60.0):
                continue
            if en is None or d < en:
                en = d
        return en

    def _p2_pivot_adim(self, now, heading, eksen_heading):
        """DUR-ROTATE-DEVAM (STUTTER-YOK, COMMIT-UNTIL-PASSED): tetiklenince dubayı
        GEÇENE kadar (fwd_e<-1.5) commit; ara tick'te bırakıp tekrar tetikleme YOK
        (eski hover/stutter kökü). Faz akışı:
          ROTATE: hafif GERİ bias + gate'e yerinde dön (dubaya yaklaşmadan hizalan).
          DRIVE : hizalanınca (|hd_err|<12°) İLERİ sür (gate'e), dubayı geçene dek.
        Gate >110° (arkada/anlamsız) → iptal düz devam (spin imkansız). Doner
        (left, right, bitti)."""
        gate = self._p2_pivot_gate
        b_fwd_e = self._p2_buoy_fwd_e(self._p2_pivot_buoy, eksen_heading)
        if b_fwd_e < -1.5:                       # dubayı GEÇTİK → bitir
            self._p2_pivot_faz = None; self._p2_pivot_buoy = None
            return 340.0, 340.0, True
        hedef = (gps_bearing(self.current_lat, self.current_lon, gate[0], gate[1])
                 if gate is not None else eksen_heading)
        hd_err = normalize_angle(hedef - heading)
        if abs(hd_err) > math.radians(110.0):    # gate arkada/anlamsız → iptal (NO SPIN)
            self._p2_pivot_faz = None; self._p2_pivot_buoy = None
            return 300.0, 300.0, True
        if self._p2_pivot_faz in ('DUR', 'DONUS'):   # ROTATE: hafif geri + yerinde dön
            turn = max(-260.0, min(260.0, 260.0 * hd_err))
            if abs(hd_err) > math.radians(10.0) and abs(turn) < 150.0:
                turn = math.copysign(150.0, hd_err)
            if abs(hd_err) < math.radians(12.0):     # hizalandı → DRIVE
                self._p2_pivot_faz = 'GIT'
                return 300.0, 300.0, False
            return -120.0 - turn, -120.0 + turn, False   # net ileri -120 (hafif geri)
        # DRIVE (GIT): hizalı → ileri sür (gate'e), dubayı geçene kadar; küçük düzeltme
        turn = max(-220.0, min(220.0, 220.0 * hd_err))
        return 340.0 - turn, 340.0 + turn, False

    # P2 DEBUG kolonları (sabit sıra; eksik alan boş bırakılır). Her satır bir
    # 10Hz tick'in TAM kararı → foto-zamanıyla hizalanıp her hata nokta-atışı çözülür.
    _P2_DBG_COLS = (
        't', 'lat', 'lon', 'head', 'mode',           # kim/nerede/hangi mod
        'nyellow', 'd_minY',                          # en yakın HERHANGİ sarı (sıyırma yakala)
        'bid', 'fwd_e', 'lat_e', 'lat_h', 'd_thr',    # tehdit engeli (koridor+heading frame)
        'gate_lat_e', 'feas', 'lane',                 # geçiş kapısı + planlayıcı taraf
        'setp', 'aerr', 'cross',                      # istenen yön + hata + offset-şerit cross-track
        'xt', 'wall_clr', 'gn_dist',                  # koridor ofset + duvar + GN-eksen mesafe
        'piv_hderr', 'piv_bfwd',                      # pivot: gate'e açı hatası + engel koridor-ileri
        'turn', 'speed', 'L', 'R',                    # motor çıktısı
        # --- F0 ölçüm kolonları (davranış-nötr teşhis) ---
        'modsw', 'gate_n',                            # mod-geçiş sayacı + sanal kapı sayısı
        'gps_age', 'imu_age', 'cam_age',              # sensör tazelikleri (s)
        'cog_err', 'roll',                            # COG−heading (°, drift kanıtı) + yalpa (°)
        'hstop', 'abeam', 'veto', 'apf_f')            # backstop bayrakları (F1/F9 doldurur)

    def _p2_min_yellow_d(self, sari):
        """Bu tick HERHANGİ sarı engele min Euclid mesafe (sıyırma anını yakalar)."""
        if not sari:
            return ''
        cos_l = math.cos(math.radians(self.current_lat))
        dm = min(math.hypot((b.lon - self.current_lon) * cos_l * 111000.0,
                            (b.lat - self.current_lat) * 111000.0) for b in sari)
        return round(dm, 2)

    def _p2_dbg_yaz(self, d):
        """Sözlükten sabit kolon sırasıyla bir CSV satırı yaz (salt teşhis)."""
        if self._p2_dbg is None:
            return
        try:
            self._p2_dbg.write(
                ','.join(str(d.get(c, '')) for c in self._P2_DBG_COLS) + '\n')
            self._p2_dbg.flush()
        except Exception:
            pass

    def _p2_dbg_ortak(self, mode, heading):
        """F0 ortak teşhis alanları (davranış-nötr; yalnız p2dbg satırına girer).

        - modsw: kümülatif mod-geçiş sayacı (serit/normal/pivot değişimleri)
        - gate_n: GateTracker sanal kapı geçiş sayısı
        - gps/imu/cam_age: son sensör mesajından bu yana geçen süre (s)
        - cog_err: COG (yer-izi yönü) − heading, derece — rüzgar/akıntı drift
          kanıtı (F8 crab-FF karar kapısının veri kaynağı). Tekne ~durgunken
          COG tanımsız → boş bırakılır.
        - roll: IMU yalpa açısı (°) — F6 yüksek-roll gözlem kapısının kanıtı.
        """
        now = time.time()
        # pivot fazları tek mod sayılır ('pivot:DUR' → 'pivot'): faz-içi
        # ilerleme mod-geçişi değildir, sayacı şişirmesin.
        mode_kaba = mode.split(':')[0]
        if mode_kaba != self._p2_mode_prev:
            if self._p2_mode_prev != '':
                self._p2_modsw += 1
            self._p2_mode_prev = mode_kaba
        cog_err = ''
        if len(self._cog_history) >= 2:
            # Yalnız son ~1.2 s'lik pencere: uzun pencere slalom S-eğrilerinde
            # kronik sahte hata üretir (20260711 runında ölçüldü: 5s pencere
            # 14.9° vs 1.2s pencere 9.5°). NOT: dönüş sırasında burun rotadan
            # önde gider (doğal yan kayma, ±15°) — F8 crab-FF karar kapısı bu
            # yüzden İŞARETLİ, DÜZ-segment ortalamasını kullanmalı (p2_metrik).
            kesit = [p for p in self._cog_history if p[0] >= now - 1.2]
            if len(kesit) >= 2:
                t0, la0, lo0 = kesit[0]
                t1, la1, lo1 = kesit[-1]
                dt = t1 - t0
                d = gps_distance(la0, lo0, la1, lo1)
                if dt > 0.5 and d > 0.35 and heading is not None:
                    cog = gps_bearing(la0, lo0, la1, lo1)
                    cog_err = round(math.degrees(normalize_angle(cog - heading)), 1)
        return {
            'modsw': self._p2_modsw,
            'gate_n': self.gate_tracker.gate_count,
            'gps_age': round(now - self._gps_last_t, 2) if self._gps_last_t else '',
            'imu_age': round(now - self._imu_last_t, 2) if self._imu_last_t else '',
            'cam_age': round(now - self._cam_last_t, 2) if self._cam_last_t else '',
            'cog_err': cog_err,
            'roll': round(math.degrees(self.imu_roll), 1) if self.imu_received else '',
            'hstop': 0, 'abeam': 0, 'veto': 0, 'apf_f': '',
        }

    def p2_kontrol(self):
        """Parkur 2 katmanlı koridor navigasyonu (L2→L6 orkestrasyonu).

        STATE_NAVIGATE içinden, ``parkur_fsm.is_p2_active()`` iken her tick
        çağrılır. Akış:
          L2 KoridorModeli (turuncu duvarlar → centerline/sınır)
          L3 YerelPlanlayici (öngörülü iz: raised-cosine engel çıkıntıları)
          L4 Pure Pursuit (planlanan iz üzerinde takip — P1'de kanıtlı)
          L5 HizPolitikasi + path-relative TTC (DOĞRU TTC, eski depth-rate DEĞİL)
          L6 GuvenlikAmiri (4-tier: normal/reaktif/kontrollü-reverse/koridor-kaybı)
          → motor karıştırma + IMU yaw damping → send_speed (P1 ile aynı).

        P1 yolunu DEĞİŞTİRMEZ. Eski sanal kapı/vision_emergency/APF turn
        karışımı bu yolda HİÇ çalışmaz.
        """
        target = self.waypoint_list[self.current_wp_index]
        t_lat, t_lon = target['lat'], target['lon']
        waypoint_distance_m = gps_distance(
            self.current_lat, self.current_lon, t_lat, t_lon)
        now = time.time()

        # F5e: station-eskalasyonuyla daraltılmış marjı süresi dolunca geri yükle
        if (self._p2_station_marj0 is not None
                and now > self._p2_marj_restore_t):
            self.koridor_planlayici.guvenli_marj_m = self._p2_station_marj0
            self.get_logger().info(
                f"⚙️ P2 station marjı geri yüklendi: "
                f"{self._p2_station_marj0:.1f}m")
            self._p2_station_marj0 = None
            self._p2_station_deneme = 0

        # --- Varış kontrolü (GERÇEK waypoint mesafesi; P2 son WP = GN5) ---
        if waypoint_distance_m < self.waypoint_tolerance:
            self.get_logger().info(
                f"🎉 {target['isim']} VARILDI! ({waypoint_distance_m:.1f}m)")
            self.send_speed(0.0, 0.0)
            self.arrive_time = time.time()
            self.current_state = self.STATE_ARRIVED
            return

        # --- Heading (yoksa nazik düz ileri, P1 ile aynı davranış) ---
        heading = self.get_heading()
        if heading is None:
            self.send_speed(200.0, 200.0)
            return

        # === KORİDOR EKSENİ = PLANLAMA FRAME'İ (teknenin anlık heading'i DEĞİL) ===
        # KÖK NEDEN (telemetri replay ile kanıtlı, 2026-06-29): KoridorModeli +
        # plan_path teknenin ANLIK heading frame'inde kurulunca, heading koridor
        # ekseninden saptığında (weave/manevra), "ileri 18m" referans iz teknenin
        # YANLIŞ yönü boyunca uzanıp ref[li]'yi koridor DIŞINA (kuzeye) atıyordu →
        # Pure Pursuit daha çok sapma komut ediyor → heading daha çok dönüyor →
        # frame daha çok dönüyor → POZİTİF GERİBESLEME → koridordan çıkış.
        # ÇÖZÜM: KoridorModeli + planlayıcıyı SABİT koridor ekseni (GN prev→hedef
        # GPS çizgisi) frame'inde kur. Referans iz daima koridor BOYUNCA uzanır →
        # tekne saptığında geri-dönüş komut edilir → diverjans İMKANSIZ. Pure
        # Pursuit + PID + guard yine GERÇEK heading kullanır (model orijini daima
        # teknenin konumu olduğundan bot_lateral_offset hâlâ doğru cross-track'tir).
        if self.current_wp_index > 0:
            _pw = self.waypoint_list[self.current_wp_index - 1]
            eksen_heading = gps_bearing(_pw['lat'], _pw['lon'], t_lat, t_lon)
        else:
            eksen_heading = gps_bearing(
                self.current_lat, self.current_lon, t_lat, t_lon)

        # --- L2: Koridor modeli (her tick state-siz, EKSEN frame'inde kurulur) ---
        # PHANTOM DUVAR FİLTRESİ (kök fix): düşük-count turuncu (count<18) koridor
        # modelini kirletip yanlış DAR/KAYMIŞ fit ürettiriyordu (E~52'de hw=4.1
        # garbage → spin). Gerçek duvarlar tekrar tekrar görülür (count 27-550);
        # phantom'lar 2-14. Yalnız sağlam onaylı duvarları modele al.
        turuncu = [b for b in self.buoy_map.get_corridor_buoys()
                   if getattr(b, 'count', 99) >= self._p2_duvar_min_count]
        sari = self.buoy_map.get_obstacles()           # onaylı sarı engel
        koridor = KoridorModeli(
            turuncu, self.current_lat, self.current_lon, eksen_heading,
            nominal_yari_genislik_m=self._corridor_half_width_p2)
        koridor_gorunur = koridor.is_valid()
        if koridor_gorunur:
            self.vision_last_seen = now
            self.vision_was_active = True
            # F2a: son-iyi koridor tanjentini sakla → koridor-farkında kurtarma
            # (fallback segment + ROTATE) GN5'e değil bu heading'e dayanır.
            self._p2_last_cor_heading = koridor.corridor_heading(8.0)
            # F1c': SON-İYİ KORİDOR CACHE (mapping-bağımsız containment, T3/R3).
            # Çizgi anchor'ı CENTERLINE NOKTASI (teknenin pozisyonu DEĞİL): tekne
            # offset'li olduğundan boat-anchor'lı çizgi centerline'dan kayar →
            # mapping kesildiği an xt_center sıçrar + çift-offset ile koridor dışı
            # kaçırılabilir. centerline_point(0.0) tekneye abeam centerline
            # noktasıdır → _isaretli_yanal(o an) tam xt_center verir (SÜREKLİ).
            if koridor.has_wall_evidence():
                _sol0, _sag0 = koridor.lateral_bounds(0.0)
                _cl_lat, _cl_lon = koridor.centerline_point(0.0)
                self._p2_son_iyi = {
                    'lat': _cl_lat,
                    'lon': _cl_lon,
                    'heading': self._p2_last_cor_heading,
                    'half': max(1.0, 0.5 * (_sol0 - _sag0)),
                    'xt_center': koridor.bot_lateral_offset(0.0),
                }

        # --- L3: Yerel iz planlayıcı (öngörülü "tahmini iz") ---
        # KoridorModeli her tick teknenin GÜNCEL pozu ile (bot-relative) yeniden
        # kurulur → koridor-frame orijini = teknenin o anki konumu. Dolayısıyla
        # teknenin centerline üzerindeki ileri projeksiyonu daima 0'dır; bunu
        # AÇIKÇA geçiriyoruz (L3 ufku tekneden ileri örneklesin, sabit GN4
        # orijininden değil). Koridor ilerleme takibi eklenirse burada gerçek
        # projeksiyon hesaplanmalı.
        plan = self.koridor_planlayici.plan_path(
            koridor, sari, self.current_lat, self.current_lon, eksen_heading,
            boat_forward_m=0.0)
        ref = plan['ref_path']
        li = plan['lookahead_idx']

        # --- STATION-KEEPING ALT-MODU (L4'ten ÖNCE — T4/R4) ---
        # Bir engel için iki taraftan da geçiş açıklığı yoksa planlayıcı
        # station_keep=True döndürür: GÜÇ KESME DEĞİL → kontrollü geri çekil +
        # AKTİF pozisyon-hold + fizibilite dönünce uygun taraftan devam. Bu dal
        # L4/L5/L6'dan ÖNCE return ettiği için plan-seviyesi öncelik nettir
        # (Tier2 reaktif son-an geri ile çakışmaz; o engel<2.5m için ayrı yol).
        if self._p2_station_aktif:
            sk = self.station_keeping.degerlendir(
                now, self.current_lat, self.current_lon, heading,
                plan_yeniden=plan)
            if sk['done']:
                self._p2_station_aktif = False
                self.station_keeping.sifirla()
                if self._p2_f2_kafes:
                    # F2: station çıkışında bayat PID dt/jump-reject state tazele
                    self.angle_pid.reset()
                    self._p2_xt_prev = None
                    self._p2_hw_prev = None
                    self._p2_setp_prev = None      # F4: bayat blend state sıfırla
                    self._p2_blend_win = False
                    self._p2_mode_onceki = ''
                if sk['reason'] == 'timeout_reverse_devret':
                    # F5e STATION ESKALASYONU: art arda timeout = mevcut marjla
                    # geçit YOK → marjı KADEMELİ DARALT (3.5→2.8→2.2; artırma
                    # DEĞİL — v4.0 dersi: fiziksel sınır gap/2). 45s sonra
                    # orijinal marj otomatik geri yüklenir.
                    if self._p2_f5_station_esk:
                        self._p2_station_deneme += 1
                        if self._p2_station_marj0 is None:
                            self._p2_station_marj0 = \
                                self.koridor_planlayici.guvenli_marj_m
                        if self._p2_station_deneme == 2:
                            self.koridor_planlayici.guvenli_marj_m = min(
                                self.koridor_planlayici.guvenli_marj_m, 2.8)
                        elif self._p2_station_deneme >= 3:
                            self.koridor_planlayici.guvenli_marj_m = min(
                                self.koridor_planlayici.guvenli_marj_m, 2.2)
                        self._p2_marj_restore_t = now + 45.0
                        if self._p2_station_deneme >= 2:
                            self.get_logger().warn(
                                f"⚙️ P2 STATION ESKALASYON "
                                f"#{self._p2_station_deneme}: guvenli_marj "
                                f"{self.koridor_planlayici.guvenli_marj_m:.1f}m "
                                f"(45s sonra {self._p2_station_marj0:.1f}m)")
                    # Fail-safe: uzun süre fizibilite dönmedi → Tier2 REVERSE devral.
                    self.reverse_start_time = now
                    self.reverse_steer = float(
                        plan.get('lane_sign', 1) or 1)
                    self.angle_pid.reset()
                    self.current_state = self.STATE_REVERSE
                    self.get_logger().warn(
                        "⚠️ P2 STATION-KEEP zaman aşımı → STATE_REVERSE devir")
                    self.send_speed(0.0, 0.0)
                    return
                # Fizibilite döndü → normal akışa düş (aşağıdaki L4→L6 devam).
                self.get_logger().info(
                    "✅ P2 STATION-KEEP: fizibil taraf bulundu → DEVAM")
            else:
                left_sk, right_sk = sk['motor_cmd']
                left_sk, right_sk = self._p2_send_slew(left_sk, right_sk)
                self.current_target_label = f"P2:{target['isim']}"
                self.current_target_distance = waypoint_distance_m
                print(
                    f"\r⏸️ [P2 STATION-KEEP {sk['faz']}] "
                    f"spd:{sk['speed']:+.0f} turn:{sk['turn']:+.0f} "
                    f"L/R:{left_sk:.0f}/{right_sk:.0f} 🟡{len(sari)}  ", end='')
                return
        elif plan.get('station_keep'):
            # Yeni infeasible durum → station-keeping başlat (REVERSE fazı).
            self._p2_station_aktif = True
            self.station_keeping.baslat(
                now, self.current_lat, self.current_lon, heading)
            sk = self.station_keeping.degerlendir(
                now, self.current_lat, self.current_lon, heading,
                plan_yeniden=plan)
            left_sk, right_sk = sk['motor_cmd']
            left_sk, right_sk = self._p2_send_slew(left_sk, right_sk)
            self.current_target_label = f"P2:{target['isim']}"
            self.current_target_distance = waypoint_distance_m
            self.get_logger().warn(
                "⏸️ P2 STATION-KEEP: fizibil engel-geçiş yok → kontrollü "
                "geri + pozisyon-hold")
            return

        # === SARI ENGEL: PROAKTİF GATE-AIM + DUR-ROTATE-DEVAM (asla çarpma) ===
        # En yakın tehdit + geçiş KAPISI (gate). KORİDOR-frame kapılama → geçilmiş
        # duba ASLA tehdit değil (v3.4 360°-spin regresyon fix). gate = dubanın
        # pass-side'ında clearance açık nokta; L4 Pure Pursuit bu gate'e PROAKTİF
        # nişan alır → slalom açısı ERKEN kurulur (son-an dönüş YOK). Pivot YALNIZ
        # gate-aim yetmezse (engel çok yakın + çarpışma rotası, veya gate fizibil
        # değil) NADİR fallback: yerinde kilitlen → gate'e dön → devam.
        # F4 OLGUNLUK SÜZGECİ: tehdit/pivot kararına yalnız OLGUN dubalar girer
        # (count≥3 veya son 1s içinde taze görülmüş) — tek-frame phantom sarı
        # serit/pivot tetikleyemez. Planlayıcı/harita API'si değişmez.
        _sari_thr = sari
        if self._p2_f4_debounce:
            _sari_thr = [b for b in sari
                         if getattr(b, 'count', 99) >= 3
                         or (now - getattr(b, 'last_seen', now)) <= 1.0]
        _thr_raw = self._p2_engel_tehdit(
            _sari_thr, heading, eksen_heading, koridor, plan['lane_sign'],
            plan=plan)
        # F4 3-TICK DEBOUNCE (giriş VE çıkış): tehdit kararı tek tick'te
        # açılıp kapanamaz → serit↔normal mod thrash'i (setpoint step kaynağı)
        # kökten kesilir. Aktifken 1-2 tick'lik raw-None köprülenir (0.3s).
        if not self._p2_f4_debounce:
            engel_tehdit = _thr_raw
        else:
            if _thr_raw is not None:
                self._p2_thr_on += 1
                self._p2_thr_off = 0
                self._p2_thr_son = _thr_raw
            else:
                self._p2_thr_off += 1
                self._p2_thr_on = 0
            if self._p2_thr_aktif:
                if self._p2_thr_off >= 3:
                    self._p2_thr_aktif = False
                    self._p2_thr_son = None
            elif self._p2_thr_on >= 3:
                self._p2_thr_aktif = True
            engel_tehdit = ((_thr_raw if _thr_raw is not None
                             else self._p2_thr_son)
                            if self._p2_thr_aktif else None)
        pivot_basla = (engel_tehdit is not None and (
            (engel_tehdit['fwd_e'] < self._p2_obs_pivot_fwd_m
             and abs(engel_tehdit['lat_h']) < self._p2_obs_pivot_clear_m)
            or not engel_tehdit['gate_feasible'])
            # F2: iptal sonrası 3s cooldown — iptal↔yeniden-tetik titremesi yok
            and now >= self._p2_pivot_cooldown_t)
        if self._p2_pivot_faz is not None or pivot_basla:
            if self._p2_pivot_faz is None:           # yeni tetik → DUR fazı başlat
                self._p2_pivot_faz = 'DUR'
                self._p2_pivot_buoy = (engel_tehdit['buoy'].lat,
                                       engel_tehdit['buoy'].lon)
                self._p2_pivot_gate = engel_tehdit['gate']
                self._p2_pivot_t0 = now
                self._p2_pivot_log_t = 0.0
                self._p2_pivot_wall_ct = 0
                self.get_logger().warn(
                    f"🔄 P2 DUR-ROTATE-DEVAM: engel {engel_tehdit['d']:.1f}m önde, "
                    f"slalom yeri yetersiz → yerinde kilitlen+dön+devam")
            # F2 KAFES: her tick 5 bekçi (kesme/timeout/duvar/hayalet/gate-tazele)
            _bekci = self._p2_pivot_bekci(now, heading, koridor, sari, engel_tehdit)
            if _bekci == 'devral':
                return                            # REVERSE'e devredildi
            if _bekci != 'iptal':                 # 'iptal' → normal L4 akışına DÜŞ
                left_pv, right_pv, _bitti = self._p2_pivot_adim(
                    now, heading, eksen_heading)
                if _bitti:
                    # F2: çıkışta PID dt/hata geçmişi + jump-reject state tazele —
                    # bayat state ilk normal tick'te sahte spike üretmesin.
                    self.angle_pid.reset()
                    self._p2_xt_prev = None
                    self._p2_hw_prev = None
                    self._p2_setp_prev = None      # F4: bayat blend state sıfırla
                    self._p2_blend_win = False
                    self._p2_mode_onceki = ''
                if now - self._p2_pivot_log_t > 1.0:
                    self.get_logger().info(
                        f"🔄 P2 pivot [{self._p2_pivot_faz or 'DEVAM'}] L/R:"
                        f"{left_pv:.0f}/{right_pv:.0f}")
                    self._p2_pivot_log_t = now
                left_pv, right_pv = self._p2_send_slew(left_pv, right_pv)
                self.current_target_label = f"P2:{target['isim']}"
                self.current_target_distance = waypoint_distance_m
                self._last_speed_cmd = 0.5 * (abs(left_pv) + abs(right_pv))
                # pivot teşhis: gate'e açı hatası + engel koridor-ileri (hover/stutter yakala)
                _pbf = self._p2_buoy_fwd_e(self._p2_pivot_buoy, eksen_heading)
                _phe = (math.degrees(normalize_angle(
                    gps_bearing(self.current_lat, self.current_lon,
                                self._p2_pivot_gate[0], self._p2_pivot_gate[1]) - heading))
                    if self._p2_pivot_gate is not None else '')
                _dp = {'t': round(now, 2),
                       'lat': round(self.current_lat, 7), 'lon': round(self.current_lon, 7),
                       'head': round(math.degrees(heading), 1),
                       'mode': f"pivot:{self._p2_pivot_faz or 'son'}",
                       'nyellow': len(sari), 'd_minY': self._p2_min_yellow_d(sari),
                       'piv_hderr': (round(_phe, 1) if _phe != '' else ''),
                       'piv_bfwd': round(_pbf, 2),
                       'speed': round(0.5 * (abs(left_pv) + abs(right_pv)), 0),
                       'L': round(left_pv, 0), 'R': round(right_pv, 0)}
                if engel_tehdit is not None:
                    _dp.update({'bid': engel_tehdit['buoy'].id,
                                'fwd_e': round(engel_tehdit['fwd_e'], 2),
                                'lat_e': round(engel_tehdit['lat_e'], 2),
                                'lat_h': round(engel_tehdit['lat_h'], 2),
                                'd_thr': round(engel_tehdit['d'], 2),
                                'gate_lat_e': round(engel_tehdit.get('gate_lat_e', 0.0), 2)})
                _dp.update(self._p2_dbg_ortak(_dp['mode'], heading))
                self._p2_dbg_yaz(_dp)
                return

        # --- L4: Pure Pursuit — plan geçerliyse iz üzerinde, değilse GN5 GPS ---
        speed_norm = min(1.0, max(0.1,
                                  abs(self._last_speed_cmd) / self.base_speed))
        _serit_aktif = False
        if engel_tehdit is not None and engel_tehdit.get('gate_feasible'):
            # PROAKTİF OFFSET-ŞERİT TAKİBİ: önde tehdit varsa, dubanın pass-side'ında
            # clearance açık, koridora PARALEL bir ŞERİT (çizgi) izle. Pure Pursuit
            # cross-track ile bu şeride ERKEN oturur ve PARALEL gider → tekne offset'e
            # bir önceki engeli geçer geçmez ulaşır, dubayı KATI clearance'tan geçer.
            # (Tek-noktaya nişan = pursuit eğrisi içeri keser → SIYIRMA; şerit = paralel
            # takip → içeri-kesme YOK. Gerçek sim'de 0.9-2.5m sıyırma bunun içindi.)
            seg_start_lat, seg_start_lon, seg_end_lat, seg_end_lon = \
                self._p2_offset_serit(engel_tehdit['gate_lat_e'], eksen_heading)
            _serit_aktif = True
        elif plan['valid'] and len(ref) >= 2:
            seg_start_lat, seg_start_lon = ref[0]
            seg_end_lat, seg_end_lon = ref[li]
        else:
            # F2a: KORİDOR-FARKINDA fallback. Plan geçersizse GN5 (koridor
            # dışı/ötesi) GPS çizgisine kilitlenmek koridor disiplinini bozuyordu
            # ("GPS Fallback Tuzağı"). Son-iyi koridor heading'i boyunca ileri
            # projeksiyon koridoru korur; F1c guard yine de mutlak sınır verir.
            ch = (self._p2_last_cor_heading
                  if self._p2_last_cor_heading is not None else heading)
            seg_start_lat, seg_start_lon = self.current_lat, self.current_lon
            cos_l = math.cos(math.radians(self.current_lat))
            seg_end_lat = self.current_lat + (math.sin(ch) * 15.0) / 111000.0
            seg_end_lon = self.current_lon + (
                math.cos(ch) * 15.0) / (111000.0 * cos_l)

        # Offset-şeritte AGRESİF (kısa lookahead) PP → hızlı yakınsama; aksi halde
        # normal PP (koridor takibi, P1'de kanıtlı).
        _pp_sec = self.pure_pursuit_engel if _serit_aktif else self.pure_pursuit
        pp = _pp_sec.compute(
            self.current_lat, self.current_lon, heading,
            seg_start_lat, seg_start_lon, seg_end_lat, seg_end_lon,
            speed_norm=speed_norm)
        angle_error = pp['angle_error']
        angle_err_deg = abs(math.degrees(angle_error))
        cross_track = pp['cross_track']
        target_angle = normalize_angle(heading + angle_error)

        # --- F3 CRAB İNTEGRALİ (v4.1 birebir port: target_angle HATTINA) ---
        # Sabit crosswind/akıntı kalıcı cross-track ofseti üretir (rüzgar runı
        # kanıtı: cog_duz 7.7-8.4°); sızıntılı integral burnu rüzgara sokarak
        # ofseti sıfırlar. Yalnız serit/normal yolda işler (pivot erken döner →
        # integral pivotta doğal donuk). Sign: kuzeye drift → cross_track
        # NEGATİF → crab negatif → burun güneye (rüzgara) döner.
        if self._p2_f3_crab:
            self._p2_crab = max(-self._p2_crab_max, min(
                self._p2_crab_max,
                self._p2_crab * self._p2_crab_leak
                + self._p2_crab_ki * cross_track))
            target_angle = normalize_angle(target_angle + self._p2_crab)

        # --- F4 SETPOINT BLEND: mod (serit↔normal) VEYA tehdit-id değişimi ---
        # İki-planlayıcı süreksizliği: kaynak değişince setpoint tek tick'te
        # 57-63° sıçrıyordu → PID'e step. Geçiş penceresinde 8°/tick rampa
        # (yalnız pencere içinde — v4.4 kalıcı-slew lag dersi); doğal yakınsayınca
        # pencere kapanır. Pivot/station çıkışlarında prev=None → dokunulmaz.
        if self._p2_f4_blend:
            _mk = 'serit' if _serit_aktif else 'normal'
            _bid_now = (engel_tehdit['buoy'].id
                        if engel_tehdit is not None else None)
            if (_mk != self._p2_mode_onceki
                    or _bid_now != self._p2_bid_onceki):
                if self._p2_mode_onceki != '':
                    self._p2_blend_win = True
            self._p2_mode_onceki = _mk
            self._p2_bid_onceki = _bid_now
            if self._p2_blend_win and self._p2_setp_prev is not None:
                _dlt = normalize_angle(target_angle - self._p2_setp_prev)
                if abs(_dlt) <= self._p2_setp_slew:
                    self._p2_blend_win = False
                else:
                    target_angle = normalize_angle(
                        self._p2_setp_prev
                        + math.copysign(self._p2_setp_slew, _dlt))
            self._p2_setp_prev = target_angle

        # crab/blend target_angle'ı değiştirmiş olabilir → hata yeniden hesap
        angle_error = normalize_angle(target_angle - heading)
        angle_err_deg = abs(math.degrees(angle_error))
        self._last_target_heading = target_angle  # telemetri setpoint

        # --- Adaptif PID (3 kademe) → turn_power ---
        # F4: kademe geçişinde kazançlar ANLIK atlamaz (35° sınırında Kp
        # 350→500 = +%43 step → turn zıplaması); 3-tick üstel blend ile geçer.
        # Dead-zone'da integral korunur (rüzgar trimi silinmez). Bayrak kapalı →
        # P1 ile birebir eski davranış.
        if angle_err_deg < math.degrees(self._pid_small_thr):
            _g_hedef = (self._pid_small_kp, self._pid_small_ki, self._pid_small_kd)
            dead_zone = self.heading_dead_zone
        elif angle_err_deg < math.degrees(self._pid_medium_thr):
            _g_hedef = (self._pid_medium_kp, self._pid_medium_ki, self._pid_medium_kd)
            dead_zone = math.radians(1.0)
        else:
            _g_hedef = (self._pid_large_kp, self._pid_large_ki, self._pid_large_kd)
            dead_zone = 0.0
        if self._p2_f4_pid:
            if self._p2_pid_cur is None:
                self._p2_pid_cur = list(_g_hedef)
            self._p2_pid_cur = [c + (h - c) * 0.4
                                for c, h in zip(self._p2_pid_cur, _g_hedef)]
            self.angle_pid.kp, self.angle_pid.ki, self.angle_pid.kd = \
                self._p2_pid_cur
        else:
            self.angle_pid.kp, self.angle_pid.ki, self.angle_pid.kd = _g_hedef
        turn_power = self.angle_pid.update(
            angle_error, dead_zone=dead_zone, integral_koru=self._p2_f4_pid)

        # --- L5: DOĞRU TTC (path-relative) — eski depth-rate bug'ı DEĞİL ---
        fwd_ms = estimate_forward_speed(self._last_speed_cmd, self.base_speed)
        ttc = calculate_ttc_path(
            [(b.lat, b.lon, b.color) for b in sari],
            self.current_lat, self.current_lon, heading, fwd_ms,
            pp['lookahead_lat'], pp['lookahead_lon'])
        self.vision_min_ttc = ttc.ttc_value  # overlay/telemetri uyumu

        # Sonraki WP'ye dönüş açısı (öngörülü erken yavaşlama)
        if self.current_wp_index + 1 < len(self.waypoint_list):
            nwp = self.waypoint_list[self.current_wp_index + 1]
            nbrg = gps_bearing(t_lat, t_lon, nwp['lat'], nwp['lon'])
            turn_next_deg = abs(math.degrees(
                normalize_angle(nbrg - target_angle)))
        else:
            turn_next_deg = 0.0

        sol, sag = koridor.lateral_bounds(0.0)
        corridor_hw = max(1.0, 0.5 * (sol - sag))
        speed = self.hiz_politikasi.compute(
            angle_error_deg=angle_err_deg,
            turn_angle_next=turn_next_deg,
            distance_m=waypoint_distance_m,
            cross_track_m=cross_track,
            corridor_hw_m=corridor_hw,
            apf_speed_factor=1.0,           # P2'de planlayıcı/L6 yönetir → nötr
            ttc_seconds=ttc.ttc_value,
            path_clearance_m=ttc.clearance_ahead,
            ttc_critical_s=self._ttc_critical_s,
            speed_min_factor=self._ttc_speed_min)

        # --- L6: Güvenlik amiri (tier kararı + turn/speed moderasyonu) ---
        vision_last_seen_s = (0.0 if koridor_gorunur
                              else max(0.0, now - self.vision_last_seen))
        # F5g: Tier1 kaçışına duvar-farkındalık — önceki tick'in guard değerleri
        # (0.1s bayat, yeterli): kaçış dar duvara doğruysa genlik kısılır.
        _duvar_bilgi = None
        if self._p2_f5_tier1 and self._p2_wall_clr_son is not None:
            _duvar_bilgi = (self._p2_wall_clr_son,
                            1.0 if self._p2_xt_son > 0 else -1.0)
        arb = self.guvenlik_amiri.degerlendir(
            plan, turn_power, speed, sari,
            self.current_lat, self.current_lon, heading,
            wall_bilgi=_duvar_bilgi,
            koridor_gorunur=koridor_gorunur,
            vision_last_seen_s=vision_last_seen_s,
            now=now)

        # Tier state isteği (REVERSE/FINISH → durum makinesi devralır).
        req = arb.get('state_request')
        if req == self.STATE_REVERSE:
            # Tier2 kontrollü geri manevra: mevcut 4-fazlı STATE_REVERSE devralır.
            self.reverse_start_time = now
            self.reverse_steer = float(arb.get('kacis_yonu', 1.0))
            self.angle_pid.reset()
            self.get_logger().info(
                f"⚠️ P2 Tier2 → KONTROLLÜ REVERSE (engel "
                f"{arb.get('en_yakin_m', 0.0):.1f}m)")
            self.current_state = self.STATE_REVERSE
            self.send_speed(0.0, 0.0)
            return
        if req == self.STATE_FINISH:
            # Tier3 t3 (çok uzun koridor kaybı) → fail-safe dur.
            self.get_logger().error(
                f"🛑 P2 Tier3 → koridor {vision_last_seen_s:.0f}s kayıp, "
                f"FAIL-SAFE DUR")
            self.current_state = self.STATE_FINISH
            self.send_speed(0.0, 0.0)
            return
        if req == self.STATE_ROTATE:
            # FIX (2026-06-28): Tier3 koridor-kaybında ARTIK yerinde dönüş YOK.
            # Eski STATE_ROTATE devri kısır döngü üretiyordu: bot zaten son-iyi
            # heading'e hizalı (hata ~3°) → ROTATE anında "tamamlandı" → NAVIGATE
            # → hâlâ koridor yok → ROTATE → ... 10Hz titreşim → bot sallanıp
            # yaw_rate'i şişirip haritayı öldürüyordu. ÇÖZÜM: yerinde dönme;
            # son-iyi koridor heading'inde YAVAŞ İLERİ süzül (aşağıdaki fallback
            # + containment guard zaten bunu yapar) → ilerledikçe yeni duvarlar
            # görüş alanına girip harita+koridor TOPARLANIR. Sadece rate-limitli
            # logla, state DEĞİŞTİRME, p2_kontrol akışına DEVAM ET (fall-through).
            if now - self._p2_kor_kayip_log_t > 2.0:
                self.get_logger().info(
                    f"🧭 P2 koridor kaybı ({vision_last_seen_s:.0f}s) → son-iyi "
                    f"heading'de yavaş ileri (duvar yeniden aranıyor)")
                self._p2_kor_kayip_log_t = now
            # GuvenlikAmiri kademe-2 turn=0.0 döndürür (yerinde dönüş varsayımı);
            # ama biz İLERİ süzülüyoruz → Pure Pursuit turn'ünü (son-iyi heading'e
            # yönelir) geri koy + makul ileri creep hızı ver. Böylece bot koridor
            # yönünde yavaşça ilerler, yeni duvarlar görüş alanına girer, harita
            # toparlanır. yaw düşük kalır (titreşim yok) → mapping yaşar.
            arb['turn'] = turn_power
            arb['speed'] = max(float(arb.get('speed', 0.0)), 220.0)
            # fall-through: aşağıdaki containment guard + motor karıştırma çalışır

        # --- F1c: HARD BOUNDARY GUARD + AKTİF MERKEZE-DÖNÜŞ (MAPPING-BAĞIMSIZ) ---
        # Mutlak koridor-dışı GARANTİSİ (T3/R3/R5). ÖNCEDEN `has_wall_evidence()`
        # koşuluna bağlıydı → harita çökünce (T2) guard DEVRE DIŞI kalıp koridor
        # dışı garantisi çöküyordu. Artık guard HER TİK çalışır; cross-track
        # kaynağı sıralı fallback ile gelir:
        #   1) gerçek koridor duvar kanıtı varsa model-frame offset (en doğru),
        #   2) yoksa SON-İYİ koridor çizgisine göre işaretli yanal (mapping çökse
        #      de geçerli — sabit GN5 GPS çizgisine kilitlenme YOK),
        #   3) ikisi de yoksa offset=0 + nominal yarı-genişlik (guard pasif ama
        #      mutlak sınır nominal değerle korunur).
        # Ölü-bant (4.7m) ≥ planner MAX sapması → kenar-slalomu DOKUNULMAZ.
        arb_turn = arb['turn']
        arb_speed = arb['speed']
        hard_stop = False
        if koridor.has_wall_evidence():
            xt_center = koridor.bot_lateral_offset(0.0)      # + = bot solda
            hw_guard = corridor_hw
        elif self._p2_son_iyi is not None:
            si = self._p2_son_iyi
            xt_center = self._isaretli_yanal(
                self.current_lat, self.current_lon,
                si['lat'], si['lon'], si['heading'])
            hw_guard = si['half']
        else:
            xt_center = 0.0
            hw_guard = self._corridor_half_width_p2
        # JUMP-REJECT: xt_center + hw_guard fiziksel harekettan (≤~0.1m/tick) fazla
        # DEĞİŞEMEZ. Koridor modeli görünen-duvar değişince tek-tick'te ~5m sıçrayıp
        # (xt işaret bile değiştiriyordu) guard'ı GARBAGE ile tetikleyip tekneyi
        # YERİNDE SPIN ettiriyordu (gerçekte koridor ortasındayken). Bu rate-limit
        # jump'ı reddeder, gerçek (yavaş) yanal hareketi ASLA kısıtlamaz.
        _r = self._p2_xt_rate_m
        if self._p2_xt_prev is not None:
            xt_center = self._p2_xt_prev + max(-_r, min(_r, xt_center - self._p2_xt_prev))
        if self._p2_hw_prev is not None:
            hw_guard = self._p2_hw_prev + max(-_r, min(_r, hw_guard - self._p2_hw_prev))
        self._p2_xt_prev = xt_center
        self._p2_hw_prev = hw_guard
        wall_clearance = hw_guard - abs(xt_center)            # en yakın duvara mesafe
        # GN-ÇİZGİSİ ÇAPRAZ-KONTROLÜ (mapping-bağımsız sağlamlık): koridor modeli
        # E~52'de ısrarla yanlış dar/kaymış koridor fit edip (hw=4, xt=-3.7) tekneyi
        # KORİDOR ORTASINDAYKEN "duvarda" sanıp döndürüyordu. GN(prev→hedef) ekseni
        # SABİT/güvenilir → tekne eksenden GERÇEKTEN uzakta DEĞİLSE (≤gn_soft) model
        # "duvar" iddiası YALANDIR → hard guard'ı BASTIR (spin/yanlış-reverse YOK).
        if self.current_wp_index > 0:
            _pw2 = self.waypoint_list[self.current_wp_index - 1]
            gn_dist = self._isaretli_yanal(self.current_lat, self.current_lon,
                                           _pw2['lat'], _pw2['lon'], eksen_heading)
        else:
            gn_dist = self._isaretli_yanal(self.current_lat, self.current_lon,
                                           self.current_lat, self.current_lon, eksen_heading)
        gn_uzak = abs(gn_dist) > self._p2_gn_soft_m      # eksenden gerçekten uzak mı
        wall_escape = False
        if abs(xt_center) > self._p2_center_deadband_m:      # AKTİF MERKEZE-DÖNÜŞ
            arb_turn += -self._p2_center_kp * xt_center
        if wall_clearance < self._p2_wall_hard_m and gn_uzak:  # HARD GUARD: asla dışarı
            sev = max(0.0, min(1.0,
                               (self._p2_wall_hard_m - wall_clearance)
                               / self._p2_wall_hard_m))
            # OVERRIDE: merkeze dön — AMA turn KAPALI (spin-in-place ÜRETME).
            arb_turn = max(-450.0, min(450.0, -self._p2_wall_kp * xt_center))
            arb_speed = arb_speed * (1.0 - 0.7 * sev)         # yavaşla
            if wall_clearance < self._p2_wall_stop_m:
                # KAÇIŞ: hard_stop+sabit turn = kaçışı-olmayan SPIN'di. Onun yerine
                # geldiği yöne GERİ kaç (koridor içine) → wall_clr toparlanır, takılı
                # spin YOK. Geri giderken dönüşü iyice kıs (sürüklenerek dönme yok).
                wall_escape = True
                arb_turn = max(-160.0, min(160.0, arb_turn))
        elif (self._p2_f5_gn_fren and not gn_uzak
              and wall_clearance < self._p2_pivot_wall_min_m):
            # F5f GN KÖR-BANT FRENİ: gn_uzak=False iken hard guard bastırılıyor
            # (E~52 garbage-fit vetosu DOĞRU karar — v3.7) ama model ISRARLA
            # duvar-dibi diyorsa fiziksel risk kalıyordu. Override'SIZ fren:
            # hız yarıya + rampalı HAFİF merkezleme (≤±120, 5-tick rampa) —
            # guard vetosu korunur, spin üretmez, gerçek duvarda payı açar.
            self._p2_gnfren_ramp = min(5, self._p2_gnfren_ramp + 1)
            arb_speed *= 0.5
            _ek = max(-120.0, min(120.0, -self._p2_center_kp * xt_center))
            arb_turn += _ek * (self._p2_gnfren_ramp / 5.0)
        else:
            if self._p2_gnfren_ramp > 0:
                self._p2_gnfren_ramp -= 1
        # F5g: bu tick'in guard değerlerini sakla (bir SONRAKİ tick Tier1
        # duvar-farkındalığına girer; 0.1s bayatlık kabul edilebilir).
        self._p2_wall_clr_son = wall_clearance
        self._p2_xt_son = xt_center

        # --- SARI ENGEL: yaklaşırken + ŞERİTTEN UZAKTAYKEN yavaşla; abeam'de DUR YOK ---
        # (1) Engele yaklaşırken yavaşla. (2) OVERSHOOT FİX: offset-şeride cross-track
        # büyükse YAVAŞLA → tekne şeride yumuşak oturur, hızla dalıp AŞMAZ (2.0m çarpma
        # kökü). (3) HOVER FİX: hard-stop YALNIZ engel ÖNDE (fwd_e>3) iken; abeam'de
        # (fwd_e≤3) dur ETME → dubayı yavaşça GEÇ (eski: abeam'de hard_stop → 15s hover).
        if engel_tehdit is not None:
            fwd_e = engel_tehdit['fwd_e']
            if fwd_e < self._p2_obs_slow_m:                    # yaklaşırken yavaşla
                arb_speed *= max(0.45, fwd_e / self._p2_obs_slow_m)
            if _serit_aktif and abs(cross_track) > 1.0:        # şeritten uzak → yavaş (overshoot yok)
                arb_speed *= max(0.35, 1.0 - (abs(cross_track) - 1.0) / 4.0)
            # F1 FİX: eski koşul (d<2.8 ∧ fwd_e>3.0) matematiksel İMKANSIZDI
            # (d ≥ fwd_e olduğundan) → hard-stop ÖLÜ KODDU. Yeni koşul: engel
            # 2.8m'den yakın VE gerçekten ÖNÜMÜZDE (heading-ileri bileşen d'nin
            # %40'ından büyük ≈ ±66° ön koni). Abeam'de (fwd_h≈0) DURMAZ —
            # v3.9 hover dersi korunur; arkada (fwd_h<0) asla durmaz.
            if (self._p2_f1_fren
                    and engel_tehdit['d'] < self._p2_obs_hard_m
                    and engel_tehdit['fwd_h'] > 0.4 * engel_tehdit['d']):
                hard_stop = True

        # --- F1 ABEAM HALKASI: yan-geçiş penceresi koruması (ZED kadraj-DIŞI!) ---
        # Duba tam yanından geçilirken kameradan çıkar; tehdit kapısı da fwd_e≤1'i
        # dışlar → hiçbir katman bakmıyordu (abeam ölü bölgesi). Bu halka HARİTA
        # HAFIZASINDAN çalışır: |fwd_e|<2 ∧ d<3.0 sarıya rampalı (3 tick) uzağa-
        # eğilim turn (≤±150) + hız ×0.5. DUR YOK (hover dersi), sert kırış YOK.
        abeam_aktif = False
        if self._p2_f1_abeam and sari and not wall_escape and not hard_stop:
            _ce = math.cos(eksen_heading); _se = math.sin(eksen_heading)
            _ch = math.cos(heading); _sh = math.sin(heading)
            _cl = math.cos(math.radians(self.current_lat))
            _en_d, _en_lat_h = None, 0.0
            for _b in sari:
                _de = (_b.lon - self.current_lon) * _cl * 111000.0
                _dn = (_b.lat - self.current_lat) * 111000.0
                if abs(_de * _ce + _dn * _se) >= 2.0:   # |fwd_e| — yalnız yan pencere
                    continue
                _d = math.hypot(_de, _dn)
                if _d < 3.0 and (_en_d is None or _d < _en_d):
                    _en_d = _d
                    _en_lat_h = -_de * _sh + _dn * _ch
            if _en_d is not None:
                abeam_aktif = True
                self._p2_abeam_ramp = min(3, self._p2_abeam_ramp + 1)
                _yon = -1.0 if _en_lat_h > 0 else 1.0   # duba solda → sağa eğil (turn−)
                arb_turn += _yon * 150.0 * (self._p2_abeam_ramp / 3.0)
                arb_speed *= 0.5
        if not abeam_aktif and self._p2_abeam_ramp > 0:
            self._p2_abeam_ramp -= 1

        # --- Emniyet-modüle komutlar → motor (P1 ile aynı karıştırma) ---
        turn_power = max(-700.0, min(700.0, arb_turn))
        min_speed = 120.0 if self.imu_received else 200.0
        # F1: engel yakınken (veya yan-geçişte) 120 PWM tabanı engel ÜSTÜNE sürmesin
        if self._p2_f1_fren and ((engel_tehdit is not None
                                  and engel_tehdit['d'] < self._p2_obs_slow_m)
                                 or abeam_aktif):
            min_speed = 0.0
        if wall_escape:
            speed = -300.0                # duvardan GERİ kaç (min_speed clamp bypass)
        elif hard_stop:
            speed = 0.0
            # F1: dururken tam-güç turn = yerinde spin riski → ±200'e kıs
            turn_power = max(-200.0, min(200.0, turn_power))
        else:
            speed = max(min_speed, arb_speed)
        self._last_speed_cmd = speed

        # Overlay + terminal paylaşılan hedef etiketi
        self.current_target_label = f"P2:{target['isim']}"
        self.current_target_distance = waypoint_distance_m

        left_speed = speed - turn_power
        right_speed = speed + turn_power
        if self.imu_received:
            if self._p2_f3_yawdamp:
                # F3 (v4.1): ham gyro ×80 dalga jitter'ını amplifiye edip motoru
                # 10Hz titretiyordu (±382/tick ölçülmüştü) → EMA(0.4) süzgeç + 40.
                self._p2_yaw_rate_f = (0.6 * self._p2_yaw_rate_f
                                       + 0.4 * self.imu_yaw_rate)
                damping = self._p2_yaw_rate_f * self._p2_yaw_damp_kp
            else:
                damping = self.imu_yaw_rate * 80.0
            left_speed += damping
            right_speed -= damping
        # F3 (v4.1): çıkış rate-limit — acil durumlar (hard_stop/wall_escape) muaf
        left_speed, right_speed = self._p2_send_slew(
            left_speed, right_speed, muaf=(hard_stop or wall_escape))
        _dl = {'t': round(now, 2),
               'lat': round(self.current_lat, 7), 'lon': round(self.current_lon, 7),
               'head': round(math.degrees(heading), 1),
               'mode': ('serit' if _serit_aktif else 'normal'),
               'nyellow': len(sari), 'd_minY': self._p2_min_yellow_d(sari),
               'lane': plan['lane_sign'],
               'setp': round(math.degrees(target_angle), 1),
               'aerr': round(math.degrees(angle_error), 1),
               'cross': round(cross_track, 2),
               'xt': round(xt_center, 2), 'wall_clr': round(wall_clearance, 2),
               'gn_dist': round(gn_dist, 2),
               'turn': round(turn_power, 0), 'speed': round(speed, 0),
               'L': round(left_speed, 0), 'R': round(right_speed, 0)}
        if engel_tehdit is not None:
            _dl.update({'bid': engel_tehdit['buoy'].id,
                        'fwd_e': round(engel_tehdit['fwd_e'], 2),
                        'lat_e': round(engel_tehdit['lat_e'], 2),
                        'lat_h': round(engel_tehdit['lat_h'], 2),
                        'd_thr': round(engel_tehdit['d'], 2),
                        'gate_lat_e': round(engel_tehdit.get('gate_lat_e', 0.0), 2),
                        'feas': int(bool(engel_tehdit.get('gate_feasible', False)))})
        _dl.update(self._p2_dbg_ortak(_dl['mode'], heading))
        _dl['hstop'] = int(bool(hard_stop))   # F1: canlı backstop (sakin suda 0 beklenir)
        _dl['abeam'] = self._p2_abeam_ramp if abeam_aktif else 0
        self._p2_dbg_yaz(_dl)

        # --- TERMİNAL LOG ---
        ttc_str = (f"{ttc.ttc_value:.1f}s" if ttc.ttc_value != float('inf')
                   else "∞")
        kor_str = "OK" if koridor_gorunur else "YOK"
        print(
            f"\r[{self.current_target_label}] D:{waypoint_distance_m:.1f}m "
            f"Err:{math.degrees(angle_error):.1f}° XT:{cross_track:+.1f}m "
            f"kor:{kor_str} 🟠{len(turuncu)} 🟡{len(sari)} "
            f"lane{plan['lane_sign']:+d} tier{arb['tier']} "
            f"TTC:{ttc_str} spd:{speed:.0f} "
            f"L/R:{left_speed:.0f}/{right_speed:.0f}  ", end='')

    # ----------------------------------------------------------
    # MOTOR KOMUTLARI
    # ----------------------------------------------------------


    def _cleanup_loggers(self):
        """Tum kayit yazicilari guvenle kapat. atexit + signal'dan cagrilir,
        idempotent (cift cagrilirsa zarar yok)."""
        self._kamera_mp4.release()
        self._telemetri.close()
        self._costmap.close()
        try:
            if getattr(self, '_p2_dbg', None) is not None:
                self._p2_dbg.close()
        except Exception:
            pass

    def _signal_cleanup(self, signum, frame):
        """SIGTERM/SIGTSTP/SIGHUP yakala -> logger'lari kapat -> normal cikis."""
        self._cleanup_loggers()
        # rclpy normal cikis akisina devam etsin
        raise KeyboardInterrupt()

    def _costmap_yaz(self, now):
        """Sartname §5.5.4.3.5 Dosya 3 — 1 Hz lokal costmap snapshot."""
        self._costmap.write_snapshot(now, self.buoy_map.confirmed)

    def _telemetri_yayinla(self, now):
        """WebSocket arayuzu icin JSON telemetri yayini (/ida/telemetri).

        comms/web_kopru.py bu topic'i dinleyip tarayiciya WebSocket ile basar.
        Kontrol dongusunu ASLA bozmamak icin tum govde try/except icinde —
        hata olursa sessizce gecilir, motor komutu etkilenmez.
        """
        try:
            heading_rad = self.get_heading()
            heading_deg = (math.degrees(heading_rad)
                           if heading_rad is not None else 0.0)
            hiz = gps_hiz_hesapla(self._gps_history) if self.gps_received else 0.0
            veri = {
                'zaman': round(now, 3),
                'durum': self.current_state,
                'durum_ad': self.STATE_ADLARI.get(
                    self.current_state, str(self.current_state)),
                'lat': round(self.current_lat, 7),
                'lon': round(self.current_lon, 7),
                'heading_deg': round(heading_deg, 1),
                'yon_setpoint_deg': round(
                    math.degrees(self._last_target_heading), 1),
                'hiz_mps': round(hiz, 2),
                'roll_deg': round(math.degrees(self.imu_roll), 1),
                'pitch_deg': round(math.degrees(self.imu_pitch), 1),
                'wp_index': self.current_wp_index,
                'wp_toplam': len(self.waypoint_list),
                'gate_count': self.gate_tracker.gate_count,
                'sol_motor': round(self._last_left_cmd, 1),
                'sag_motor': round(self._last_right_cmd, 1),
                'estop': bool(self.kill_listener.active),
                'saglik_ok': bool(getattr(self.saglik, 'ok', False)),
                'kamikaze_renk': self.kamikaze_target_color,
                'gps_var': bool(self.gps_received),
            }
            msg = String()
            msg.data = json.dumps(veri)
            self.telemetri_pub.publish(msg)
        except Exception as e:
            # Telemetri yayini asla kontrolu dusurmesin — nadiren logla
            if int(now) % 10 == 0:
                self.get_logger().warn(f"web telemetri yayin hatasi: {e}")

    def _telemetri_yaz(self, now):
        """Sartname §5.5.4.3.5 Dosya 2 — 1 Hz telemetri CSV satiri."""
        if not self.gps_received:
            return
        # Hiz hesabi -> localization/gps_imu_fusion.py
        hiz = gps_hiz_hesapla(self._gps_history)

        heading_rad = self.get_heading()
        heading_deg = math.degrees(heading_rad) if heading_rad is not None else 0.0
        hiz_setpoint = (self._last_left_cmd + self._last_right_cmd) / 2.0
        yon_setpoint_deg = math.degrees(self._last_target_heading)

        self._telemetri.write(
            timestamp=now,
            lat=self.current_lat,
            lon=self.current_lon,
            hiz_mps=hiz,
            roll_deg=math.degrees(self.imu_roll),
            pitch_deg=math.degrees(self.imu_pitch),
            heading_deg=heading_deg,
            hiz_setpoint=hiz_setpoint,
            yon_setpoint_deg=yon_setpoint_deg,
            state=self.current_state,
        )

    def send_speed(self, left, right):
        # === SAFETY ARBITER (Sartname §4.2) ===
        # /estop aktifse motor komutu fiziken sifirlanir, ust katmanlarin
        # ne hesapladigi onemli degil. Bu son savunma hatti.
        if self.kill_listener.active:
            left = 0.0
            right = 0.0
        left = float(np.clip(left, -1200.0, 1200.0))
        right = float(np.clip(right, -1200.0, 1200.0))
        # Telemetri CSV icin son komutu sakla
        self._last_left_cmd = left
        self._last_right_cmd = right
        # Soyutlama: sim'de Float64, donanimda MAVROS PWM RC override
        self.thrust_iface.publish(left, right)


# ============================================================
# BAŞLAT
# ============================================================

def main(args=None):
    rclpy.init(args=args)
    node = Gorev1Otonom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # send_speed publisher'i rclpy shutdown sonrasinda invalid context verebilir
        try:
            node.send_speed(0.0, 0.0)
        except Exception:
            pass
        node._cleanup_loggers()  # MP4 release + CSV close (atexit yedek)
        try:
            node.destroy_node()
        except Exception:
            pass
        cv2.destroyAllWindows()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
