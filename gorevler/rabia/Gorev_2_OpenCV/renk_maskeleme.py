import argparse
from pathlib import Path

import cv2
import numpy as np


def maskele(resim):
    hsv = cv2.cvtColor(resim, cv2.COLOR_BGR2HSV)
    # Kırmızı, HSV renk çemberinin iki ucunda yer alır.
    ilk = cv2.inRange(hsv, (0, 80, 80), (10, 255, 255))
    son = cv2.inRange(hsv, (170, 80, 80), (179, 255, 255))
    maske = cv2.bitwise_or(ilk, son)
    maske = cv2.morphologyEx(maske, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return maske, cv2.bitwise_and(resim, resim, mask=maske)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("fotograf", help="Kırmızı şamandıra fotoğrafı")
    args = parser.parse_args()
    resim = cv2.imread(args.fotograf)
    if resim is None:
        parser.error("Fotoğraf açılamadı. Dosya yolunu kontrol et.")
    maske, sonuc = maskele(resim)
    klasor = Path("ciktilar")
    klasor.mkdir(exist_ok=True)
    for ad, veri in [("1_orijinal", resim), ("2_maske", maske), ("3_sonuc", sonuc)]:
        yol = klasor / (ad + ".png")
        if not cv2.imwrite(str(yol), veri):
            raise OSError(str(yol))
        print(yol)
    print("Seçilen piksel sayısı:", cv2.countNonZero(maske))
