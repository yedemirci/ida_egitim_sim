# ROS 2 ile sayı iletimi

Ubuntu 24.04 üzerinde ROS 2 Jazzy ve colcon kurulu olmalı. Yeni terminalde Gorev_3_ROS2 klasörünü aç. İlk terminalde aşağıdaki komutları çalıştır.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select sayi_iletisim
source install/setup.bash
ros2 run sayi_iletisim yayinci
```

İkinci terminali aynı klasörde aç.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run sayi_iletisim dinleyici
```

Yayıncı her saniye /sayi kanalına bir Int32 tam sayısı gönderir. Dinleyici bağlandığı andan sonraki sayıları gösterir. İlk aldığı sayı sıfır olmak zorunda değildir.

İki terminali yan yana getirip aynı sayıların geçtiğini gösteren kısa bir ekran kaydı al. Her terminalde Ctrl+C ile durdur. Teslimde src klasörünü ve kaydı paylaş. build, install ve log klasörlerini ekleme.
