"""/estop kill-switch dinleyicisi (Sartname §4.2 + KTR §3.2.5).

std_msgs/Bool: data=True -> safety_active True (motor sifirla),
data=False -> normale don. Donanim GPIO kesintisi paralel calisir;
ikisi bagimsiz savunma hattidir.

Eski yer: gorev1_otonom.py estop_callback + init blogu (safety_active flag).
"""
from std_msgs.msg import Bool


class KillListener:
    """/estop topic dinleyici. .active boolean disaridan polling icin.

    Caller'in motor yayinindan once `if kill_listener.active: zero out`
    arbiter mantigini uygulamasi gerekir (final savunma hatti).
    """

    def __init__(self, node, topic='/estop'):
        self.node = node
        self.topic = topic
        self.active = False
        node.create_subscription(Bool, topic, self._on_estop, 10)
        node.get_logger().info(
            f"🛡️  {topic} dinleniyor (Sartname §4.2)")

    def _on_estop(self, msg: Bool):
        new_state = bool(msg.data)
        if new_state == self.active:
            return
        self.active = new_state
        if new_state:
            self.node.get_logger().error(
                "🛑 ACIL DURDURMA AKTIF — motor komutlari sifirlanacak")
        else:
            self.node.get_logger().warn(
                "✅ Acil durdurma kaldirildi — normale donuldu")
