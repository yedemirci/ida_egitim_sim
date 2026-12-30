import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32

class Yayinci(Node):
    def __init__(self):
        super().__init__('yayinci')
        self.pub = self.create_publisher(Int32, 'sayi', 10)
        self.sayac = 0
        self.create_timer(1.0, self.yayinla)

    def yayinla(self):
        msg = Int32()
        msg.data = self.sayac
        self.pub.publish(msg)
        self.get_logger().info(f'Yayınlandı: {msg.data}')
        self.sayac += 1

def main(args=None):
    rclpy.init(args=args)
    dugum = Yayinci()
    rclpy.spin(dugum)
    dugum.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
