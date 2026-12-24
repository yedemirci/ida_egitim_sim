import cv2
import numpy as np 

img = cv2.imread("hafta2/şamandıra.jpeg")
if img is None:
    print("DOSYA BULUNAMADI!")
    exit()

renk = "kirmizi"
if renk == "kirmizi":
    print("Kırmızı renk seçildi")
elif renk == "yesil":
    print("Yeşil renk seçildi")
elif renk == "sari":
    print("Sarı renk seçildi")
else:
    print("Desteklenmeyen renk")
    exit()

print(img.shape)
eski_yükseklik = img.shape[0]
genişlik = img.shape[1]
yeni_genişlik = 640
print(eski_yükseklik)
print(genişlik)
yeni_yükseklik = eski_yükseklik * (yeni_genişlik / genişlik)
yeniyükseklik1 = int(yeni_yükseklik)
img2 = cv2.resize(img, (640, yeniyükseklik1))
print("boyutların değiştiği halin verileri: ", img2.shape)


img2_yükseklik = img2.shape[0]
img2_genişlik = img2.shape[1]
toplam_piksel_sayısı = img2_yükseklik * img2_genişlik

img3 = cv2.GaussianBlur(img2, (7, 7),0)
cv2.imshow("yazgit", img3)
cv2.imshow("yazgit2", img2)
img4 = cv2.cvtColor(img3, cv2.COLOR_BGR2HSV)
print("blur halin boyutları: ", img4.shape)

if renk == "sari":
    alt_sinir = np.array([20, 80, 80])
    üst_sinir = np.array([35, 255, 255])
    mask = cv2.inRange(img4, alt_sinir, üst_sinir)
elif renk == "yesil":
    alt_sinir = np.array([35, 80, 80])
    üst_sinir = np.array([85, 255, 255])
    mask = cv2.inRange(img4, alt_sinir, üst_sinir)
elif renk == "kirmizi":
    alt_sinir = np.array([0, 80, 100])
    üst_sinir = np.array([10, 255, 255])
    alt_sinir1 = np.array([170, 80, 100])
    üst_sinir1 = np.array([179, 255, 255])
    a = cv2.inRange(img4, alt_sinir, üst_sinir)
    b = cv2.inRange(img4, alt_sinir1, üst_sinir1)
    mask = cv2.bitwise_or(a, b)

sonuc = cv2.bitwise_and(img3, img3, mask=mask)
beyaz_piksel_sayısı = cv2.countNonZero(mask)


print("Toplam piksel sayısı: ", toplam_piksel_sayısı)
print("Beyaz piksel sayısı: ", beyaz_piksel_sayısı)
yüzde = beyaz_piksel_sayısı / toplam_piksel_sayısı * 100
print("Beyaz piksel yüzsdesi: ", yüzde)

cv2.imshow("sonuc", sonuc)
cv2.imshow("maske", mask)
cv2.imwrite("hafta2/orijinal.jpg", img2)
cv2.imwrite("hafta2/maske.png", mask)
cv2.imwrite("hafta2/sonuc.jpg", sonuc)
cv2.waitKey(0)
cv2.destroyAllWindows()