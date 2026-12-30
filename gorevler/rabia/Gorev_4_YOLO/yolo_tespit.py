import argparse
from pathlib import Path

from ultralytics import YOLO


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("dosya", type=Path)
    args = parser.parse_args()
    if not args.dosya.is_file():
        parser.error("Fotoğraf veya video bulunamadı.")
    model = YOLO("yolo26n.pt")
    # Video karelerini bellekte toplamak yerine sırayla işle.
    sonuclar = model.predict(source=str(args.dosya), stream=True, save=True,
                             conf=0.35, project="ciktilar", name="tespit")
    kare = 0
    kutu = 0
    for sonuc in sonuclar:
        kare += 1
        kutu += len(sonuc.boxes)
        if kare == 1:
            print("Kayıt klasörü:", sonuc.save_dir)
    print(f"İşlenen kare: {kare} | Toplam kutu: {kutu}")


if __name__ == "__main__":
    main()
