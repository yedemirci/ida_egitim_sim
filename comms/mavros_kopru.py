"""MAVROS köprüsü — sim/donanım itki yayını + ARM/MODE servisleri (KTR §3.2.3/§3.2.5).

İki çalışma kipi:
  * sim_mode=True  → mevcut `/wamv/thrusters/{left,right}/thrust` (Float64)
                       Gazebo Garden WAM-V thruster pluginine direkt yazar.
  * sim_mode=False → `/mavros/rc/override` (OverrideRCIn) — Cube Orange
                       ArduPilot'a PWM komutu + ARM/MODE servisleri + heartbeat
                       abonesi. mavros_msgs paketi yoksa otomatik sim'e düşer.

KTR §3.2.3 alintisi:
    "Motorlarin calisma modunun secimi MAVROS servisleriyle yapilir:
     arm/disarm icin /mavros/cmd/arming, mod icin /mavros/set_mode
     kullanilir; otonom seyirde ArduRover GUIDED modundadir."

KTR §3.2.5 alintisi:
    "heartbeat, /mavros/imu/data, /mavros/global_position/global ve
     /mavros/battery topic'leri geri okunup loglanir."

PWM eşlemesi (±max_thrust → 1000–2000 µs):
  pwm = int(neutral + (thrust / max_thrust) * span)
  clamp [pwm_min, pwm_max]

Faz 7 yukseltmesi (2026-06-27): ARM/DISARM/GUIDED servis + heartbeat
abonesi eklendi (KTR uyumu). Sim modunda bu cagrilar pas geciliyor.
"""
import time

from std_msgs.msg import Float64

try:
    from mavros_msgs.msg import OverrideRCIn, State  # type: ignore
    from mavros_msgs.srv import CommandBool, SetMode  # type: ignore
    from sensor_msgs.msg import BatteryState  # type: ignore
    _MAVROS_OK = True
except Exception:
    OverrideRCIn = None  # type: ignore
    State = None  # type: ignore
    CommandBool = None  # type: ignore
    SetMode = None  # type: ignore
    BatteryState = None  # type: ignore
    _MAVROS_OK = False


class ThrustInterface:
    """Sol/sağ motor itki komutu için soyutlama katmanı + KTR §3.2.3 ARM/MODE.

    Yarışma kodu `iface.publish(left, right)` çağırır; arkadaki yayın
    sim_mode'a göre değişir → algoritma kodu donanımdan habersiz kalır.

    Yeni API (Faz 7):
      iface.arm()         — /mavros/cmd/arming True
      iface.disarm()      — /mavros/cmd/arming False
      iface.set_guided()  — /mavros/set_mode GUIDED
      iface.last_heartbeat — son MAVROS State heartbeat zamani (saglik kontrol)
      iface.last_battery_v — son batarya gerilimi (telemetri loglama)
    """

    SIM_MAX_THRUST = 1200.0
    PWM_NEUTRAL = 1500
    PWM_SPAN = 500
    PWM_MIN = 1000
    PWM_MAX = 2000
    RC_CH_LEFT = 0
    RC_CH_RIGHT = 2
    RC_CHANNELS = 18

    def __init__(self, node, sim_mode=True,
                 left_topic='/wamv/thrusters/left/thrust',
                 right_topic='/wamv/thrusters/right/thrust',
                 rc_topic='/mavros/rc/override',
                 thrust_max=None, pwm_neutral=None, pwm_span=None,
                 pwm_min=None, pwm_max=None,
                 rc_ch_left=None, rc_ch_right=None, rc_channels=None):
        self.node = node
        self.sim_mode = sim_mode
        self.left_topic = left_topic
        self.right_topic = right_topic
        self.rc_topic = rc_topic
        if thrust_max is not None:
            self.SIM_MAX_THRUST = thrust_max
        if pwm_neutral is not None:
            self.PWM_NEUTRAL = pwm_neutral
        if pwm_span is not None:
            self.PWM_SPAN = pwm_span
        if pwm_min is not None:
            self.PWM_MIN = pwm_min
        if pwm_max is not None:
            self.PWM_MAX = pwm_max
        if rc_ch_left is not None:
            self.RC_CH_LEFT = rc_ch_left
        if rc_ch_right is not None:
            self.RC_CH_RIGHT = rc_ch_right
        if rc_channels is not None:
            self.RC_CHANNELS = rc_channels

        if not sim_mode and not _MAVROS_OK:
            node.get_logger().warn(
                "⚠️ sim_mode=False istendi ama mavros_msgs bulunamadı → "
                "SIM moduna düşülüyor.")
            self.sim_mode = True

        # MAVROS servis/heartbeat state
        self.last_heartbeat = 0.0   # KTR §3.2.5 saglik
        self.last_battery_v = None  # KTR §3.2.5 loglama
        self.last_state_mode = None
        self.last_state_armed = False

        if self.sim_mode:
            self.pub_left = node.create_publisher(Float64, left_topic, 10)
            self.pub_right = node.create_publisher(Float64, right_topic, 10)
            node.get_logger().info(
                f"🔌 ThrustInterface: SIM ({left_topic}, {right_topic})")
        else:
            self.pub_rc = node.create_publisher(OverrideRCIn, rc_topic, 10)
            # KTR §3.2.3 ARM/MODE servis client'leri
            self._arm_cli = node.create_client(CommandBool, '/mavros/cmd/arming')
            self._mode_cli = node.create_client(SetMode, '/mavros/set_mode')
            # KTR §3.2.5 state heartbeat + battery abonesi
            node.create_subscription(State, '/mavros/state',
                                     self._state_cb, 10)
            node.create_subscription(BatteryState, '/mavros/battery',
                                     self._battery_cb, 10)
            node.get_logger().info(
                f"🔌 ThrustInterface: MAVROS ({rc_topic}, ch{self.RC_CH_LEFT+1}/"
                f"ch{self.RC_CH_RIGHT+1}, PWM {self.PWM_MIN}-{self.PWM_MAX}µs)"
                f" + ARM/MODE/STATE/BATTERY")

    # ----------------------------------------------------------
    # KTR §3.2.3: ARM / DISARM / GUIDED servis cagrilari
    # ----------------------------------------------------------

    def arm(self):
        """Otopilot ARM. KTR §3.2.3 'otonom seyirde ArduRover GUIDED modunda'.
        Sim'de pas. Servis erisimi yoksa False."""
        if self.sim_mode:
            self.node.get_logger().info("[MAVROS-sim] ARM atlandi (sim modu)")
            return True
        if not self._arm_cli.wait_for_service(timeout_sec=2.0):
            self.node.get_logger().warn("⚠️ /mavros/cmd/arming servisi yok")
            return False
        req = CommandBool.Request()
        req.value = True
        future = self._arm_cli.call_async(req)
        self.node.get_logger().info("[MAVROS] ARM komutu gonderildi")
        return True

    def disarm(self):
        """Otopilot DISARM (KTR §4.6 gorev sonu emniyet)."""
        if self.sim_mode:
            self.node.get_logger().info("[MAVROS-sim] DISARM atlandi (sim modu)")
            return True
        if not self._arm_cli.wait_for_service(timeout_sec=2.0):
            self.node.get_logger().warn("⚠️ /mavros/cmd/arming servisi yok")
            return False
        req = CommandBool.Request()
        req.value = False
        self._arm_cli.call_async(req)
        self.node.get_logger().info("[MAVROS] DISARM komutu gonderildi")
        return True

    def set_guided(self):
        """ArduRover GUIDED modu (KTR §3.2.3 otonom seyir)."""
        if self.sim_mode:
            self.node.get_logger().info("[MAVROS-sim] GUIDED atlandi (sim modu)")
            return True
        if not self._mode_cli.wait_for_service(timeout_sec=2.0):
            self.node.get_logger().warn("⚠️ /mavros/set_mode servisi yok")
            return False
        req = SetMode.Request()
        req.custom_mode = 'GUIDED'
        self._mode_cli.call_async(req)
        self.node.get_logger().info("[MAVROS] set_mode GUIDED gonderildi")
        return True

    # ----------------------------------------------------------
    # KTR §3.2.5: State / Battery callbacks
    # ----------------------------------------------------------

    def _state_cb(self, msg):
        """MAVROS State callback: heartbeat + mode + armed."""
        self.last_heartbeat = time.time()
        self.last_state_mode = msg.mode
        self.last_state_armed = msg.armed

    def _battery_cb(self, msg):
        """MAVROS Battery callback: telemetri CSV loglama icin."""
        self.last_battery_v = msg.voltage

    # ----------------------------------------------------------
    # Mevcut: PWM esleme + publish
    # ----------------------------------------------------------

    def _thrust_to_pwm(self, thrust):
        norm = max(-1.0, min(1.0, thrust / self.SIM_MAX_THRUST))
        pwm = int(self.PWM_NEUTRAL + norm * self.PWM_SPAN)
        return max(self.PWM_MIN, min(self.PWM_MAX, pwm))

    def publish(self, left_thrust, right_thrust):
        """Sol/sağ itki yayını."""
        left_thrust = max(-self.SIM_MAX_THRUST,
                          min(self.SIM_MAX_THRUST, left_thrust))
        right_thrust = max(-self.SIM_MAX_THRUST,
                           min(self.SIM_MAX_THRUST, right_thrust))

        if self.sim_mode:
            ml = Float64()
            ml.data = float(left_thrust)
            mr = Float64()
            mr.data = float(right_thrust)
            self.pub_left.publish(ml)
            self.pub_right.publish(mr)
        else:
            msg = OverrideRCIn()
            ch = [0] * self.RC_CHANNELS
            ch[self.RC_CH_LEFT] = self._thrust_to_pwm(left_thrust)
            ch[self.RC_CH_RIGHT] = self._thrust_to_pwm(right_thrust)
            msg.channels = ch
            self.pub_rc.publish(msg)
