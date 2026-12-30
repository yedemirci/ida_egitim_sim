# Kırmızı şamandırayı renkle ayırma

Kırmızı şamandıra içeren bir fotoğrafı bu klasöre samandira.jpg adıyla koy. Bu klasörde terminal aç.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install opencv-python numpy
python renk_maskeleme.py samandira.jpg
```

ciktilar klasöründe orijinal görüntüyü, siyah-beyaz maskeyi ve renkli sonucu karşılaştır. Beyaz pikseller seçilen alanlardır. Maskenin tamamı siyahsa ışığı ve renk aralığını kontrol et. Kırmızı bir kıyafet de seçilebilir, çünkü yöntem nesnenin şeklini tanımaz.

Teslim için bu üç PNG dosyasını ekle. .venv klasörünü yükleme.
