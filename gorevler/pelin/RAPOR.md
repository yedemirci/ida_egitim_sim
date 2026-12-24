# Görev Raporu — Pelin

**Branch:** `uye/pelin`

---

## Görev 1**

**Görev tanımı:** \<!-- takım liderinin verdiği görevi buraya yaz -->

**Ne yaptım:**
\<!-- adım adım: hangi komutları çalıştırdın, hangi modu/varyantı koştun -->

**Sonuç:**
<!-- ölçüm varsa buraya yapıştır:
python3 scripts/p2_metrik.py gorevler/pelin/p2dbg_<tarih>.csv
ilerleme_m / d_minY_min / wall_clr_min / tick_d_lt_2.5 satırları yeter -->

**Değiştirdiğim dosyalar (varsa):**
\<!-- örn: config/mission.yaml — p2_obs_clear_m 3.6 → 4.0, çünkü ... -->

**Gözlemler / sorular:**
\<!-- tekne neden öyle davrandı sence? anlamadığın bir şey oldu mu? -->

**Gazebo RTF değeri:** \<!-- Gazebo penceresinin sağ altında yazar, örn. 0.95 -->

**---**
\<!-- Yeni görev geldiğinde "## Görev 2" başlığıyla aynı şablonu aşağıya ekle -->


## Görev 1

**Görev tanımı:** 
hız ve yön yorumlama

**Ne yaptım:**
Kullanıcıdan hızı m/s cinsinden aldım
Hız değerinin negatif olmamasını ve sayısal bir değer olup olmadığını kontrol ettim
Kullanıcıdan 0 ile 359 derece arasında yön bilgisi aldım.
Hatalı veya aralık dışında girilen değerler için try/except kullanarak hata kontrolü yaptım.
Hızı km/sa birimine 3.6, knot birimine 1.944 katsayısıyla dönüştürdüm.
Hız dönüşümlerini iki ondalık basamakla ekrana yazdırdım.
Hız ve yön dönüşümlerini ayrı fonksiyonlar içerisinde gerçekleştirdim. hiz_cevir(ms) ve ana_yon(derece) fonksiyonlarını oluşturdum.
Girilen derece değerini Kuzey, Doğu, Güney veya Batı ana yönlerinden birine dönüştürdüm.
Programın sürekli çalışmasını sağlayan bir döngü oluşturdum.
Kullanıcı hız girişi yerine q yazdığında programın "Görüşürüz!" mesajıyla sonlanmasını sağladım.



**Değiştirdiğim dosyalar (varsa):**


**Gözlemler / sorular:**


**Gazebo RTF değeri:** <!-- Gazebo penceresinin sağ altında yazar, örn. 0.95 -->

---
<!-- Yeni görev geldiğinde "## Görev 2" başlığıyla aynı şablonu aşağıya ekle -->

---

## Görev 2

**Görev tanımı:** 
renk maskeleme
**Ne yaptım:**
Resmi okuduk, seçilen rengin geçerliliğini kontrol ettik eğer kırmızı yeşil sarı haricinde bir renkse program kapandı.
Görüntünün boyutlarını öğrendim ve yeniden boyutlandırdım
Yeniden boyutlandırdığım görüntünün toplam pikselini hesapladım
Görüntüyü bulanıklaştırdım ve hsv renk uzayına dönüştürdüm
En sonunda maskeleme yaparak görüntüleri kaydettim

**Sonuç:**
Kırmızı renk seçildi
(550, 363, 3)
550
363
boyutların değiştiği halin verileri:  (969, 640, 3)
blur halin boyutları:  (969, 640, 3)
Toplam piksel sayısı:  620160
Beyaz piksel sayısı:  85125
Beyaz piksel yüzsdesi:  13.726296439628483

**Değiştirdiğim dosyalar (varsa):**


**Gözlemler / sorular:**


**Gazebo RTF değeri:** 

---





