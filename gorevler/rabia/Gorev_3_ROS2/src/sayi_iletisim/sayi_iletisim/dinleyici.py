import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32


def main():
    rclpy.init()
    dugum = Node("sayi_dinleyici")
    def al(mesaj):
        dugum.get_logger().info(f"Alındı: {mesaj.data}")

    dugum.create_subscription(Int32, "/sayi", al, 10)
    try:
        rclpy.spin(dugum)
    except KeyboardInterrupt:
        pass
    finally:
        dugum.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
