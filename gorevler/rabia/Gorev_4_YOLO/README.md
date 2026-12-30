# Hazır YOLO modeliyle fotoğraf ve video analizi

Bu klasöre bir fotoğraf ve kısa bir video koy. Ubuntu terminalinde bu klasörde çalıştır.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install ultralytics
python yolo_tespit.py tekne.jpg
python yolo_tespit.py video.mp4
```

İlk çalıştırmada model internetten indirilir. Her çalıştırmada terminalde gösterilen klasörü aç. Görüntüdeki kutuları gerçek nesnelerle karşılaştır. Aynı nesne videonun birçok karesinde sayılabileceği için toplam kutu sayısı benzersiz nesne sayısı değildir.

## Deney notları

- Model YOLO26n, güven eşiği 0,35. Özel eğitim yapılmıyor.
- İlk denemede tekne veya insan içeren görüntü seç. Hazır modelde özel şamandıra sınıfı beklenmez.
- Fotoğrafta doğru bulunan nesneler — Henüz denenmedi.
- Videoda kaçırılan veya yanlış etiketlenen nesneler — Henüz denenmedi.

Teslimde notları gerçek gözlemlerle güncelle ve işaretli görseli ekle. Model ağırlıklarını ve .venv klasörünü yükleme.
