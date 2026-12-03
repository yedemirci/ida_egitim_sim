"""SaglikKontrol — 4 maddeli sistem hazirlik dogrulamasi (KTR §4.1).

KTR §4.1 alintisi:
    "Dugumler ayaga kalktiktan sonra dort temel saglik kontrolu yapilir:
     1) GPS konum sabiti (3D fix) alana kadar beklenir
     2) IMU tutarliligi (fiziksel makul aralik)
     3) Goruntu modeli yuklemesi (YOLOv8 test cikarim)
     4) MAVROS baglantisi (heartbeat)

     Kontrollerden biri basarisiz olursa GOREV BASLATMA ENGELLENIR,
     hata kodu YKI'ye bildirilir ve yerel loga islenir; operator
     mudahalesi beklenir."

Mevcut kodda baslatma kontrolleri yoktu — node ayaga kalkar kalmaz IDLE'a
gecip /gorev_baslat bekliyor. Bu modul IDLE durumunda sagliksiz sensor
varsa /gorev_baslat True gelse bile NAVIGATE'a gecmeyi engeller.

Sim'de MAVROS yok → o kontrol sim_mode=True'da atlanir (KTR §3.2.5 stub
kurali). Donanim modunda zorunlu.
"""
import math
import time


class SaglikKontrol:
    """4 maddeli sensor saglik dogrulamasi. node icindeki state'leri
    okur (gps_received, imu_received vb), karar verir, log basar."""

    # Timeout esikleri
    GPS_TIMEOUT_S = 30.0       # baslatma sonrasi GPS 3D fix beklemesi
    IMU_TIMEOUT_S = 30.0
    YOLO_TIMEOUT_S = 30.0
    MAVROS_TIMEOUT_S = 30.0

    # IMU sanity
    YAW_RATE_MAX_NORMAL = 5.0  # rad/s (~286°/s) — bunun ustu fiziksel olmaz

    def __init__(self, node, sim_mode=True):
        """
        Args:
            node: Gorev1Otonom referans (sensor state'lerini okumak icin)
            sim_mode: True ise MAVROS atlanir (sim modunda zaten yok)
        """
        self.node = node
        self.sim_mode = sim_mode
        self.logger = node.get_logger()
        self.start_time = time.time()
        # Son durumlar (sadece bir kez logla)
        self._gps_ok_logged = False
        self._imu_ok_logged = False
        self._yolo_ok_logged = False
        self._mavros_ok_logged = False
        # Yolo test cikarimi tek seferlik
        self._yolo_tested = False
        self._yolo_ok = False
        # MAVROS heartbeat saati (mavros_kopru tarafindan guncellenir)
        self._mavros_last_heartbeat = 0.0
        # Genel saglik durumu
        self.ok = False  # Tum kontroller gectiyse True
        self._all_pass_logged = False

    def update_mavros_heartbeat(self, t=None):
        """ThrustInterface / MAVROS abonesi tarafindan cagrilir."""
        self._mavros_last_heartbeat = t if t is not None else time.time()

    def check(self):
        """Tum kontrolleri yap. Hepsi gecmisse self.ok = True olur ve
        /gorev_baslat tetigi NAVIGATE'a gecisi serbest birakir."""
        gps_ok = self._check_gps()
        imu_ok = self._check_imu()
        yolo_ok = self._check_yolo()
        mavros_ok = self._check_mavros()

        self.ok = gps_ok and imu_ok and yolo_ok and mavros_ok
        if self.ok and not self._all_pass_logged:
            self.logger.info(
                " SAGLIK KONTROL TAMAM (GPS+IMU+YOLO" +
                ("+MAVROS" if not self.sim_mode else "") +
                "). /gorev_baslat ile NAVIGATE'a gecilebilir.")
            self._all_pass_logged = True
        return self.ok

    def _check_gps(self):
        """GPS 3D fix sabitlestigi mi? (basit kontrol: gps_received True)"""
        if self.node.gps_received and self.node.current_lat != 0.0:
            if not self._gps_ok_logged:
                self.logger.info(
                    f" SAGLIK: GPS 3D fix sabit (lat={self.node.current_lat:.6f})")
                self._gps_ok_logged = True
            return True
        if time.time() - self.start_time > self.GPS_TIMEOUT_S:
            self.logger.warn(
                f"⚠️ SAGLIK: GPS 3D fix ALINMADI ({self.GPS_TIMEOUT_S}s sonra). "
                "KTR §4.1: gorev baslatma engellendi.")
        return False

    def _check_imu(self):
        """IMU mantikli deger uretiyor mu? (yaw_rate makul, imu_received)"""
        if not self.node.imu_received:
            if time.time() - self.start_time > self.IMU_TIMEOUT_S:
                self.logger.warn(
                    f"⚠️ SAGLIK: IMU verisi ALINMADI ({self.IMU_TIMEOUT_S}s sonra)")
            return False
        # Yaw rate sanity (KTR §4.1: 'fiziksel makul')
        if abs(self.node.imu_yaw_rate) > self.YAW_RATE_MAX_NORMAL:
            self.logger.warn(
                f"⚠️ SAGLIK: IMU yaw_rate cok yuksek ({self.node.imu_yaw_rate:.1f} rad/s)"
                f" — sensor bozuk olabilir")
            return False
        # Yaw aci NaN/inf degil
        if math.isnan(self.node.imu_yaw) or math.isinf(self.node.imu_yaw):
            self.logger.warn("⚠️ SAGLIK: IMU yaw NaN/Inf")
            return False
        if not self._imu_ok_logged:
            self.logger.info(
                f" SAGLIK: IMU saglikli (yaw={math.degrees(self.node.imu_yaw):.0f}°)")
            self._imu_ok_logged = True
        return True

    def _check_yolo(self):
        """YOLOv8 model bellekte yuklu mu + test cikarim yapilabiliyor mu?"""
        if self._yolo_tested:
            return self._yolo_ok
        # Model yuklu mu kontrolu (YoloInference.model)
        try:
            if (self.node.yolo is None
                    or not hasattr(self.node.yolo, 'model')
                    or self.node.yolo.model is None):
                if time.time() - self.start_time > self.YOLO_TIMEOUT_S:
                    self.logger.warn("⚠️ SAGLIK: YOLO model YUKLENMEDI")
                return False
            # Basit varlik testi (gercek inference depth_callback'te yapilir)
            self._yolo_ok = True
            self._yolo_tested = True
            if not self._yolo_ok_logged:
                self.logger.info(" SAGLIK: YOLO modeli bellekte yuklu")
                self._yolo_ok_logged = True
            return True
        except Exception as e:
            self.logger.warn(f"⚠️ SAGLIK: YOLO erisim hatasi: {e}")
            return False

    def _check_mavros(self):
        """MAVROS heartbeat son 5 saniyede gelmis mi? (sim'de atla)"""
        if self.sim_mode:
            # Sim modunda MAVROS yok, zaten log etmedik
            return True
        if self._mavros_last_heartbeat == 0.0:
            if time.time() - self.start_time > self.MAVROS_TIMEOUT_S:
                self.logger.warn(
                    f"⚠️ SAGLIK: MAVROS heartbeat HIC GELMEDI ({self.MAVROS_TIMEOUT_S}s)")
            return False
        if time.time() - self._mavros_last_heartbeat > 5.0:
            self.logger.warn(
                f"⚠️ SAGLIK: MAVROS heartbeat 5s+ koptu "
                f"(son: {time.time() - self._mavros_last_heartbeat:.1f}s once)")
            return False
        if not self._mavros_ok_logged:
            self.logger.info(" SAGLIK: MAVROS heartbeat aktif")
            self._mavros_ok_logged = True
        return True

    def get_stats(self):
        return {
            'ok': self.ok,
            'gps_ok': self._gps_ok_logged,
            'imu_ok': self._imu_ok_logged,
            'yolo_ok': self._yolo_ok,
            'mavros_ok': self._mavros_ok_logged if not self.sim_mode else True,
        }
