import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32


def main():
    rclpy.init()
    dugum = Node("sayi_yayinci")
    kanal = dugum.create_publisher(Int32, "/sayi", 10)
    sayac = 0

    def gonder():
        nonlocal sayac
        kanal.publish(Int32(data=sayac))
        dugum.get_logger().info(f"Gönderildi: {sayac}")
        sayac += 1

    dugum.create_timer(1.0, gonder)
    try:
        rclpy.spin(dugum)
    except KeyboardInterrupt:
        pass
    finally:
        dugum.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
