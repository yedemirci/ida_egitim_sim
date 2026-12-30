import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32


class Dinleyici(Node):
    def __init__(self):
        super().__init__('dinleyici')
        self.sub = self.create_subscription(Int32, 'sayi', self.geldi, 10)
        self.gelen_sayilar = []

    def geldi(self, msg):
        sayi = msg.data
        durum = "çift" if sayi % 2 == 0 else "tek"
        self.get_logger().info(f'Gelen sayı: {sayi} ({durum})')

        self.gelen_sayilar.append(sayi)
        if len(self.gelen_sayilar) % 5 == 0:
            ortalama = sum(self.gelen_sayilar) / len(self.gelen_sayilar)
            self.get_logger().info(f'O ana kadar gelen sayıların ortalaması: {ortalama:.2f}')


def main(args=None):
    rclpy.init(args=args)
    dugum = Dinleyici()
    rclpy.spin(dugum)
    dugum.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
