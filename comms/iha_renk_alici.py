"""IHA renk alici stub (Sartname §5.5.3.1 + KTR §6.2).

IHA uzerinde tespit edilen Parkur 3 hedef rengi (sari/turuncu) 433 MHz LoRa
MAVLink ile IDA YKI'ye yayilir, YKI rolesi olarak /iha/hedef_renk topic'inden
IDA'ya iletilir (std_msgs/String: "yellow" | "orange" | "none").

Sartname §5.5.3.1: bu deger sadece arac harekete baslamadan once kabul edilir
(STATE_INIT veya STATE_IDLE). Sonra reddedilir.

Eski yer: gorev1_otonom.py iha_renk_callback.
"""
from std_msgs.msg import String


class IhaRenkAlici:
    """/iha/hedef_renk dinleyici.

    Gelen string normalize edilir (Turkce/Ingilizce kabul), valid_states
    icindeyse node.kamikaze_target_color set edilir.
    """

    # Kabul edilen string alias'lari (lower'da)
    YELLOW_ALIAS = ('yellow', 'sari', 'sarı')
    ORANGE_ALIAS = ('orange', 'turuncu')
    NONE_ALIAS = ('none', 'kapali', 'kapalı', '')

    def __init__(self, node, valid_states=None, topic='/iha/hedef_renk'):
        """valid_states: iterable of int — sadece bu state'lerde kabul.
        None ise (STATE_INIT, STATE_IDLE) varsayilir."""
        self.node = node
        if valid_states is None:
            valid_states = (node.STATE_INIT, node.STATE_IDLE)
        self.valid_states = set(valid_states)
        node.create_subscription(String, topic, self._on_renk, 10)
        node.get_logger().info(
            f"📡 {topic} dinleniyor (Sartname §5.5.3.1, 433 MHz LoRa rölesi)")

    def _on_renk(self, msg: String):
        val = str(msg.data).lower().strip()
        if val in self.YELLOW_ALIAS:
            new_color = 'yellow'
        elif val in self.ORANGE_ALIAS:
            new_color = 'orange'
        elif val in self.NONE_ALIAS:
            new_color = None
        else:
            self.node.get_logger().warn(
                f"⚠️  /iha/hedef_renk gecersiz: '{val}' (yellow|orange|none)")
            return

        # Sartname §5.5.3.1: sadece harekete baslamadan once kabul.
        if self.node.current_state not in self.valid_states:
            self.node.get_logger().warn(
                f"⚠️  /iha/hedef_renk reddedildi (Sartname §5.5.3.1): "
                f"hareket basladi, renk artik degistirilemez. "
                f"Gelen: {new_color}")
            return

        if new_color != self.node.kamikaze_target_color:
            self.node.kamikaze_target_color = new_color
            etiket = (
                'SARI' if new_color == 'yellow'
                else 'TURUNCU' if new_color == 'orange'
                else 'KAPALI')
            self.node.get_logger().info(
                f"📡 İHA renk override: {etiket} (Sartname §5.5.3.1 OK)")
