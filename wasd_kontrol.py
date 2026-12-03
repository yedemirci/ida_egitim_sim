import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
import sys, select, termios, tty

msg = """
Selo'nun Güncellenmiş WASD Kontrolcüsü 🚤
-------------------------------------------
HAREKET (Basılı tuttuğun sürece çalışır):
        w (İleri)
   a (Sol)   s (Geri)   d (Sağ)

HIZ AYARI:
   Yukarı Ok (↑) : Hızı Artır
   Aşağı Ok  (↓) : Hızı Azalt

Çıkmak için: CTRL+C
-------------------------------------------
"""

class WASDController(Node):
    def __init__(self):
        super().__init__('wasd_controller')
        self.left_pub = self.create_publisher(Float64, '/wamv/thrusters/left/thrust', 10)
        self.right_pub = self.create_publisher(Float64, '/wamv/thrusters/right/thrust', 10)
        self.speed = 300.0  # Başlangıç hızı
        self.settings = termios.tcgetattr(sys.stdin)

    def get_key(self):
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
        if rlist:
            key = sys.stdin.read(1)
            if key == '\x1b':
                key += sys.stdin.read(2)
        else:
            key = ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key

    def run(self):
        print(msg)
        try:
            while rclpy.ok():
                key = self.get_key()
                
                # --- İŞTE EKLENEN HAYAT KURTARICI KISIM ---
                if key == '\x03':  # Ctrl+C tuş kombinasyonunun ham karakter karşılığı
                    print("\n[BİLGİ] Ctrl+C algılandı. Motorlar durduruluyor ve çıkış yapılıyor... 🛑")
                    break
                # ------------------------------------------

                left_val = 0.0
                right_val = 0.0

                if key == 'w':
                    left_val, right_val = self.speed, self.speed
                    print("\rSürüş: İleri 🌊          ", end='')
                elif key == 's':
                    left_val, right_val = -self.speed, -self.speed
                    print("\rSürüş: Geri 🔙           ", end='')
                elif key == 'a': 
                    left_val, right_val = -self.speed, self.speed
                    print("\rSürüş: Sola Dönüş ↩️      ", end='')
                elif key == 'd': 
                    left_val, right_val = self.speed, -self.speed
                    print("\rSürüş: Sağa Dönüş ↪️      ", end='')
                elif key == '\x1b[A': # Yukarı Ok
                    self.speed += 50.0
                    print(f"\rGüç Artırıldı: {self.speed} 🚀", end='')
                elif key == '\x1b[B': # Aşağı Ok
                    self.speed = max(0.0, self.speed - 50.0)
                    print(f"\rGüç Azaltıldı: {self.speed} 🐢", end='')
                else:
                    left_val, right_val = 0.0, 0.0
                    if key == '':
                        print("\rSürüş: Beklemede... 🛑    ", end='')

                self.publish_thrust(left_val, right_val)

        except Exception as e:
            print(f"\nHata: {e}")
        finally:
            # Program kapanırken motorları sıfırlar, böylece araç başıboş ilerlemez
            self.publish_thrust(0.0, 0.0)

    def publish_thrust(self, left, right):
        l_msg, r_msg = Float64(), Float64()
        l_msg.data, r_msg.data = float(left), float(right)
        self.left_pub.publish(l_msg)
        self.right_pub.publish(r_msg)

def main():
    rclpy.init()
    node = WASDController()
    node.run()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
