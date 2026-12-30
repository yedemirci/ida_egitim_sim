import sys
import cv2
import numpy as np


renk = input("Lütfen aramak istediğiniz rengin baş harfini yazın (k, s veya y): ")
if renk == "k":
    renk = "kirmizi"
    img = cv2.imread("samandira.jpg")
elif renk == "s":
    renk = "sari"
    img = cv2.imread("samandira_sari.jpg")
elif renk == "y":
    renk = "yesil"
    img = cv2.imread("samandira_yesil.jpg")
else:
    print("Geçersiz renk!")
    sys.exit(1)

if img is None:
    print("Hata: herhangi bir 'samandira' dosyası bulunamadı veya okunamadı!")
    sys.exit(1)

yukseklik, genislik, _ = img.shape

print("Görüntü çözünürlüğü: "+str(genislik)+"x"+str(yukseklik))
print("Aranan renk: "+ renk)

yeni_genislik = 640
oran = yeni_genislik / genislik
yeni_yukseklik = int(yukseklik * oran)
kucuk = cv2.resize(img, (yeni_genislik, yeni_yukseklik))
print(str(yeni_genislik)+"x"+str(yeni_yukseklik))

bulanik = cv2.GaussianBlur(kucuk, (5, 5), 0)
hsv = cv2.cvtColor(bulanik, cv2.COLOR_BGR2HSV)

#---------maske oluşturma
if renk == "kirmizi":
    maske1 = cv2.inRange(hsv, np.array([0, 140, 120]), np.array([10, 255, 255]))
    maske2 = cv2.inRange(hsv, np.array([170, 120, 70]), np.array([179, 255, 255]))
    maske = cv2.bitwise_or(maske1, maske2)
elif renk == "sari":
    maske = cv2.inRange(hsv, np.array([20, 100, 100]), np.array([35, 255, 255]))
elif renk == "yesil":
    maske = cv2.inRange(hsv, np.array([60, 120, 100]), np.array([85, 255, 255]))
else:
    print("Hata: Geçersiz renk seçimi! 'kirmizi', 'sari' veya 'yesil' kullanın.")
    sys.exit(1)


sonuc = cv2.bitwise_and(kucuk, kucuk, mask=maske)

beyaz_piksel = cv2.countNonZero(maske)
toplam_piksel = yeni_genislik * yeni_yukseklik
yuzde = (beyaz_piksel / toplam_piksel) * 100
print("Maskedeki piksel: "+str(beyaz_piksel)+"  %"+str(yuzde))


cv2.imwrite("orijinal.jpg", kucuk)
cv2.imwrite("maske.png", maske)
cv2.imwrite("sonuc.jpg", sonuc)
print("Kaydedildi: orijinal.jpg, maske.png, sonuc.jpg")
