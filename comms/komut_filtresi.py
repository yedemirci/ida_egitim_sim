"""Komut kabul filtresi (Sartname §5.5.3.1 + KTR §4.3).

Iki ROS 2 topic dinler:
  /gorev_baslat (std_msgs/Bool) — True ise IDLE -> NAVIGATE
  /gorev_sonu   (std_msgs/Bool) — True ise her state -> FINISH + motor sifir

Yaris sirasinda operator mudahalesi yasak; bu node baska Twist/cmd_vel
gibi topic'leri dinlemiyor, sadece /estop + bu ikisi + /iha/hedef_renk
ile sinirli (Sartname §5.5.3.1).

Eski yer: gorev1_otonom.py gorev_baslat_callback + gorev_sonu_callback.
"""
from std_msgs.msg import Bool


class KomutFiltresi:
    """/gorev_baslat ve /gorev_sonu komut abonesi.

    Node referansi tutar, durum makinesini ve send_speed'i node uzerinden
    cagirir. Subscribe'lar init'te kurulur.
    """

    def __init__(self, node,
                 baslat_topic='/gorev_baslat',
                 sonu_topic='/gorev_sonu'):
        self.node = node
        node.create_subscription(Bool, baslat_topic, self._on_baslat, 10)
        node.create_subscription(Bool, sonu_topic, self._on_sonu, 10)
        node.get_logger().info(
            "🔒 Komut filtresi: /estop + /gorev_baslat + /gorev_sonu "
            "(Sartname §5.5.3.1)")

    def _on_baslat(self, msg: Bool):
        """Sartname §4.3 + §5.5.3.1: gorev baslatma. Sadece IDLE'de True kabul.
        KTR §4.1: ek olarak SAGLIK KONTROLU OK olmali (GPS+IMU+YOLO+MAVROS).
        """
        if not bool(msg.data):
            return
        if self.node.current_state != self.node.STATE_IDLE:
            self.node.get_logger().warn(
                f"⚠️  /gorev_baslat reddedildi: state={self.node.current_state} "
                f"(sadece IDLE kabul eder)")
            return
        # KTR §4.1 saglik kontrolu
        if hasattr(self.node, 'saglik') and not self.node.saglik.ok:
            stats = self.node.saglik.get_stats()
            self.node.get_logger().warn(
                f"⚠️  /gorev_baslat REDDEDILDI: saglik kontrol BASARISIZ "
                f"{stats} (KTR §4.1: gorev baslatma engellendi)")
            return
        # KTR §3.2.3: otonom seyirde GUIDED + ARM (donanim modunda)
        if hasattr(self.node, 'thrust_iface'):
            self.node.thrust_iface.set_guided()
            self.node.thrust_iface.arm()
        self.node.get_logger().info(
            "🚀 GOREV BASLATMA komutu alindi — IDLE → NAVIGATE")
        self.node.current_state = self.node.STATE_NAVIGATE

    def _on_sonu(self, msg: Bool):
        """Sartname §5.5.3.1: gorev sonu komutu. STATE_FINISH'e cek + motor 0.
        KTR §4.6: ek olarak MAVROS DISARM gonder (donanim modunda)."""
        if not bool(msg.data):
            return
        if self.node.current_state == self.node.STATE_FINISH:
            return
        self.node.get_logger().warn(
            "🏁 GOREV SONU komutu alindi — STATE_FINISH'e geciliyor")
        self.node.current_state = self.node.STATE_FINISH
        self.node.send_speed(0.0, 0.0)
        # KTR §4.6 gorev sonu guvenli sonlandirma
        if hasattr(self.node, 'thrust_iface'):
            self.node.thrust_iface.disarm()
