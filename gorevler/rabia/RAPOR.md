# Görev Raporu — Rabia

**Branch:** `uye/rabia` · **Durum:** İlk dört görev için ara teslim

## Görev 1 — Hız ve yön

Gorev_1_Python/hiz_yon.py hız ve pusula açısını yorumlar. Yön hesabında bir tam tur sekiz eşit bölgeye ayrılır.

| Hız (m/s) | Açı | Doğrulanan sonuç |
|---|---|---|
| 0 | 360° | Duruyor · Kuzey |
| 2 | -90° | Orta · Batı |
| 3,5 | 95° | Orta · Doğu |
| 5 | 180° | Hızlı · Güney |

Dört örnekte de yorumla fonksiyonu beklenen sonucu verdi.

## Görev 2 — OpenCV

Gorev_2_OpenCV/renk_maskeleme.py görüntüyü HSV biçimine çevirip kırmızı bölgeleri ayırır. 20 × 20 piksellik test verisinde üst yarıdaki 200 kırmızı piksel seçildi, alt yarıdaki 200 mavi piksel dışarıda kaldı.

Gerçek şamandıra fotoğrafıyla deneme ve üç görselin eklenmesi bekliyor. Işık değişiminin maskeye etkisi henüz ölçülmedi.

## Görev 3 — ROS 2

Gorev_3_ROS2/src içinde sayi_iletisim paketi hazırlandı. Yayıncı ve dinleyici /sayi kanalında Int32 mesajları kullanacak şekilde yazıldı. Ubuntu 24.04 ve ROS 2 Jazzy üzerinde derleme, iletişim testi ve ekran kaydı bekliyor.

## Görev 4 — YOLO

Gorev_4_YOLO/yolo_tespit.py fotoğraf ve video girdileri için hazırlandı. Model YOLO26n, güven eşiği 0,35. Gerçek görüntü ve video üzerinde çalıştırma, işaretli görsel ve tespit notları bekliyor.

Bu dört çalışma için Gazebo simülasyonu çalıştırılmadı. RTF ölçümü yok.
