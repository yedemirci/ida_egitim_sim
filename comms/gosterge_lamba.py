"""GostergeLamba — Sistem durum lambasi (KTR §3.2.5).

KTR §3.2.5 alintisi:
    "Gosterge lambasi (kirmizi/sari/yesil): Karar katmaninin urettigi
     'sistem durumu' bilgisine gore renk degistirir; KIRMIZI sistemin
     tamamen kapali ve motorlarin durdurulmus oldugunu, SARI MANUEL modu,
     YESIL ise OTONOM modu gosterir."

Sim'de fiziksel GPIO yok → /ida/lamba_durum (std_msgs/String) topic'i
yayinlanir ('kirmizi'/'sari'/'yesil'). Donanim modunda Jetson GPIO'ya
yazilir (TODO: hardware code).

Durum esleme:
  - STATE_INIT, FINISH, kill aktif       → 'kirmizi' (DISARM)
  - STATE_IDLE, IDLE-gibi (manuel kabul) → 'sari'   (manuel/bekleme)
  - STATE_NAVIGATE / kamikaze / dairesel → 'yesil'  (otonom)
"""
from std_msgs.msg import String


class GostergeLamba:
    """Karar katmaninin sistem durum bilgisini lamba rengine cevirir.

    main_node her tick'te `lamba.update_state(state, kill_active)` cagirir.
    /ida/lamba_durum topic'ine 'kirmizi'/'sari'/'yesil' yayin.
    """

    KIRMIZI = 'kirmizi'
    SARI = 'sari'
    YESIL = 'yesil'

    def __init__(self, node, topic='/ida/lamba_durum'):
        self.node = node
        self.pub = node.create_publisher(String, topic, 10)
        self.current_color = None  # Onceki rengi hatirla (degisirse yayin)
        node.get_logger().info(
            f"💡 GostergeLamba: {topic} (KTR §3.2.5)")

    def update_state(self, ros_state, kill_active=False,
                     init_states=(0,), idle_states=(10,),
                     finish_states=(3,)):
        """Sistem durumuna gore lamba rengini hesapla ve yayinla.

        Args:
            ros_state: node.current_state (int sabit)
            kill_active: KillListener.active
            init_states: kirmizi olmasi gereken INIT durumlari
            idle_states: sari olmasi gereken IDLE/manuel durumlari
            finish_states: kirmizi (DISARM) olmasi gereken FINISH durumlari
        """
        if kill_active or ros_state in init_states or ros_state in finish_states:
            color = self.KIRMIZI
        elif ros_state in idle_states:
            color = self.SARI
        else:
            color = self.YESIL  # NAVIGATE / KAMIKAZE / ROTATE / REVERSE / TARAMA

        if color != self.current_color:
            msg = String()
            msg.data = color
            self.pub.publish(msg)
            self.current_color = color
            self.node.get_logger().info(
                f"💡 LAMBA: {color.upper()} (state={ros_state}, kill={kill_active})")
