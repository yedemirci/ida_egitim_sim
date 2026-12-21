# İDA Eğitim Simülasyonu — GİSBİR GEMDTEK AR-GE

TEKNOFEST 2026 İnsansız Deniz Aracı yarışması için takımın **güncel parkuru ve
güncel otonom algoritması**. Gazebo'da WAM-V teknesi, Parkur 1 (nokta takip) ve
Parkur 2'yi (engelli koridor) otonom ya da elle sürer. Amaç: parkuru tanımak,
algoritmanın nasıl karar verdiğini görmek, el alışkanlığı kazanmak.

---

## 🚩 EKİP ÜYELERİ: BURADAN BAŞLA

Herkesin adına bir branch var. Görevini **sadece kendi branch'ine** yüklersin.

| Üye | Branch adı |
|---|---|
| Pelin | `uye/pelin` |
| Eren | `uye/eren` |
| Alper | `uye/alper` |
| Furkan | `uye/furkan` |
| Rabia | `uye/rabia` |
| Fatıma Zehra | `uye/fatima-zehra` |

Aşağıdaki komutlarda `uye/ADIN` yazan yere **kendi branch adını** yaz
(örn. `uye/pelin`).

### A) İlk sefer (bir kez)

**Repoyu daha önce indirdiysen** (kurulumu yaptıysan):
```bash
cd ~/ida_egitim_sim
git pull                      # takım liderinin son eklediklerini al
git fetch origin              # yeni branch'leri gör
git switch uye/ADIN           # kendi branch'ine geç
```

**Repoyu hiç indirmediysen:** önce aşağıdaki **Bölüm 2 (Kurulum)**'u yap, sonra
yukarıdaki üç komutu çalıştır.

**Kontrol et:**
```bash
git branch --show-current     # kendi branch adını yazmalı, örn: uye/pelin
ls gorevler/                  # kendi adınla bir klasör görmelisin
```

> ⚠️ `push` için GitHub davetini kabul etmiş olman gerekir (e-postana gelir).
> Kabul etmediysen 3. adımda "403 / Permission denied" hatası alırsın.

### B) Her çalışmada

```bash
cd ~/ida_egitim_sim
git branch --show-current     # 1) DOĞRU branch'te misin? (uye/ADIN olmalı)
./baslat.sh p2                # 2) simülasyonla çalış (seçenekler: Bölüm 3)
```

Görevini `gorevler/ADIN/RAPOR.md` dosyasına yaz (şablon hazır, sadece doldur).
Bir koşunun ölçümünü eklemek istersen:
```bash
cp logs/p2dbg_<tarih>.csv gorevler/ADIN/
```

### C) Göndermeye hazır olunca

```bash
git add gorevler/ADIN/                     # + değiştirdiğin başka dosya varsa onu da
git commit -m "Görev 1: kısa açıklama"
git push
```

İlk `push`'ta **Username:** GitHub kullanıcı adın, **Password:** GitHub token'ın
(hesap şifren çalışmaz). Token nasıl alınır: GitHub → sağ üst profil →
Settings → Developer settings → Personal access tokens → Fine-grained tokens →
Generate new token → Repository access: `ida_egitim_sim` → Permissions →
**Contents: Read and write** → oluştur, çıkan metni kopyala, Password'e yapıştır
(yazarken ekranda görünmez, normal).

### D) İnceleme iste (Pull Request)

GitHub'da repo sayfasını aç → üstte çıkan **"Compare & pull request"** butonuna
bas (çıkmazsa: **Pull requests → New pull request**, solda `main`, sağda
`uye/ADIN`) → açıklamadaki kontrol listesini doldur → **Create pull request**.

Düzeltme istenirse aynı branch'te düzelt ve tekrar `git push` yap; PR kendiliğinden
güncellenir.

### Kurallar

- ❌ `main`'e push yapma, başkasının branch'ine dokunma, PR'ı kendin birleştirme.
- ✅ Her zaman `git branch --show-current` ile kendi branch'inde olduğunu kontrol et.
- 🆘 Bir şey ters giderse hiçbir şeyi silme, takım liderine yaz.

Daha fazla ayrıntı ve sık hatalar: **[KATKI_REHBERI.md](KATKI_REHBERI.md)**

---

## 1. Gereksinimler

| | |
|---|---|
| İşletim sistemi | **Ubuntu 24.04** (başka sürümde çalışmaz) |
| RAM | 16 GB önerilir (8 GB'ta yavaş) |
| Ekran kartı | NVIDIA önerilir. Yoksa da çalışır, ama YOLO ve Gazebo yavaşlar |
| Disk | ~15 GB boş alan |
| İnternet | Kurulumda ve **ilk** simülasyon açılışında gerekli |

---

## 2. Kurulum (bir kez, ~15-30 dk)

```bash
sudo apt update && sudo apt install -y git     # yeni Ubuntu'da git kurulu gelmez
cd ~
git clone https://github.com/yedemirci/ida_egitim_sim.git
cd ida_egitim_sim
./kurulum.sh
```

> **Daha önce ROS 2 / Gazebo kurduysan da `./kurulum.sh`'ı ÇALIŞTIR.** Kurulu
> olanları atlar, sadece eksikleri ve takımın simülatörünü (VRX) kurar. Sadece
> `baslat.sh` yetmez; VRX derlenmeden `Önce kurulum: ./kurulum.sh` hatası verir.
> Gazebo'nun doğru sürümü **Harmonic**'tir ve ROS ile otomatik gelir; ayrıca
> Gazebo Garden kurmana gerek yok.

`kurulum.sh` şunları yapar: ROS 2 Jazzy yoksa kurar (Gazebo Harmonic de onunla
gelir), gerekli paketleri ve YOLO'yu kurar, resmi VRX simülatörünü takımın
kullandığı sabit sürümde `~/ida_vrx_ws` klasörüne indirip derler. Arada şifren
(sudo) sorulur. Script'i tekrar çalıştırmak güvenlidir; yapılmış adımları atlar.

Sonunda `KURULUM TAMAM ✅` görmelisin. Görmediysen bkz. **Bölüm 7**.

---

## 3. Çalıştırma

```bash
cd ~/ida_egitim_sim
./baslat.sh p1          # TAM PARKUR: P1 başından başla, P2'ye otomatik geç
./baslat.sh p2          # Sadece Parkur 2 (engelli koridor)
./baslat.sh dalgali     # Parkur 2 + 6 m/s yan rüzgar (zor mod)
./baslat.sh p1 manuel   # Otonom yok — tekneyi W/A/S/D ile SEN sür
./baslat.sh varyant     # farklı engel dizilimlerini listeler
./baslat.sh varyant varyant_rastgele_42     # birini seçip koş
```

Akış: Gazebo açılır (ilk seferde 1-2 dk), kamera penceresi açılır, algoritma
sağlık kontrolünü yapar ve **"Görevi başlatmak için ENTER'a bas"** der. ENTER'a
basınca tekne kendi kendine yola çıkar.

**Kapatmak:** terminalde `Ctrl+C`. Her şey (Gazebo dahil) kapanır.

Manuel modda tuşlar: **W** ileri, **S** geri, **A/D** dönüş, **↑/↓ ok** gücü
artır/azalt. Tuşu bırakınca tekne durur. Terminal penceresi seçili olmalı.

---

## 4. Ekranda ne görüyorsun?

- **Gazebo penceresi:** dünya. Turuncu dubalar = koridor duvarı, sarı dubalar = engel.
- **Kamera penceresi (rqt):** teknedeki ZED kameranın gördüğü. YOLO bu görüntüden
  dubaları tanır.
- **Terminal satırı** (P2'de, saniyede 10 kez güncellenir):

```
[P2:GN5] D:34.5m Err:-18.6° XT:-2.0m kor:OK 🟠16 🟡10 lane+1 tier0 TTC:2.3s spd:418 L/R:456/379
```

| Alan | Anlamı |
|---|---|
| `D` | Hedef noktaya (GN5) kalan mesafe |
| `Err` | İstenen yön ile teknenin baktığı yön arasındaki fark |
| `XT` | Koridor merkezine göre yan kayma (+ sol / − sağ) |
| `kor` | Koridor modeli kurulabildi mi (`OK`) / kayıp mı (`YOK`) |
| 🟠 🟡 | Haritadaki onaylı turuncu / sarı duba sayısı |
| `lane` | Engelden hangi taraftan geçecek (+1 sol, −1 sağ) |
| `tier` | Güvenlik seviyesi: 0 normal, 1 kaçınma, 2 geri manevra, 3 koridor kaybı |
| `TTC` | Önündeki engele çarpma süresi tahmini |
| `spd`, `L/R` | Hız komutu ve sol/sağ motor itkisi |

Parkur: **GN1 → GN4** Parkur 1 (nokta takip), **GN4 → GN5** Parkur 2 (engelli
koridor, sarı dubalardan kaçınarak). GN4'e varınca P2 modu otomatik açılır.

---

## 5. Kayıtlar ve analiz

Her otonom koşu `logs/` klasörüne yazar:

| Dosya | İçerik |
|---|---|
| `p2dbg_*.csv` | Her 0.1 sn'deki karar: konum, mod, engel mesafesi, motor komutu |
| `telemetri_*.csv` | Yarışma formatında telemetri (1 Hz) |
| `costmap_*.csv` | Dubaların haritası (1 Hz) |
| `kamera_*.mp4` | YOLO kutulu kamera videosu |

Koşunun karnesi:
```bash
python3 scripts/p2_metrik.py logs/p2dbg_<tarih>.csv
```
En önemli satırlar: `ilerleme_m` (ne kadar gitti), `d_minY_min` (sarı dubaya en
yakın mesafe; 2.5 m altı tehlikeli), `wall_clr_min` (duvara en yakın),
`tick_d_lt_2.5` (çarpma riskli an sayısı; 0 olmalı).

Kendi engel dizilimini üret:
```bash
python3 scripts/p2_sdf_varyant.py --rastgele 123      # 123 = istediğin sayı
./baslat.sh varyant varyant_rastgele_123
```

---

## 6. Kod haritası (merak edene)

| Dosya / klasör | Ne yapar |
|---|---|
| `gorev1_otonom.py` | Ana düğüm: durum makinesi, P1/P2 akışı, motor karışımı |
| `perception/` | YOLO duba tespiti + derinlikten mesafe |
| `mission/obstacle_map.py` | Dubaları GPS haritasına işler (kameradan çıksa da hatırlar) |
| `mission/koridor_modeli.py` | Turuncu dubalardan koridor duvarı ve merkez çizgisi çıkarır |
| `mission/yerel_planlayici.py` | Önündeki dubalara göre geçiş tarafı ve yol planlar |
| `control/` | Pure Pursuit, PID, APF |
| `safety/guvenlik_amiri.py` | Tier 0-3 güvenlik katmanı |
| `config/*.yaml` | Ayarlanabilir parametreler (değiştirip dene, sonra geri al!) |

---

## 7. Sık sorunlar

| Belirti | Çözüm |
|---|---|
| `Ubuntu 24.04 gerekli` | Başka sürümde çalışmaz; 24.04 kur |
| `VRX derlemesi başarısız` | Hata satırını takım lideriyle paylaş |
| Gazebo 3 dk'da açılmadı | İlk açılış modelleri indiriyor; internetini kontrol et, tekrar dene. Sonra `logs/gazebo_son.log` |
| Gazebo çok yavaş / donuyor | Diğer programları kapat; NVIDIA sürücüsü kurulu mu (`nvidia-smi`) |
| Tekne hiç kıpırdamıyor | ENTER'a bastın mı? Terminalde `IDLE → NAVIGATE` yazmalı |
| `Önce kurulum: ./kurulum.sh` | Kurulum tamamlanmamış, tekrar çalıştır |
| Ctrl+C sonrası Gazebo açık kaldı | `pkill -f "gz sim"` |

---

## 8. Dört haftalık eğitim önerisi

| Hafta | Hedef | Ne yap |
|---|---|---|
| 1 | Parkuru tanı | `p1 manuel` ve `p2 manuel` ile tekneyi elle sür. Koridoru ve sarı engelleri ezberle |
| 2 | Algoritmayı izle | `p1` ve `p2` otonom koş. Terminal satırını oku: tekne neden o tarafa döndü? Bölüm 4 |
| 3 | Ölç ve karşılaştır | `dalgali` ve varyantları koş, her koşuyu `p2_metrik.py` ile ölç. Hangi dizilim zor, neden? |
| 4 | Parametreyle oyna | `config/mission.yaml`'da bir değeri değiştir, koş, ölç, geri al. Bulduğunu takıma raporla |

**Kural:** algoritmada bir şey değiştirdiysen kendi kopyanda kalsın; takımın
ana koduna ancak takım lideriyle konuşarak girer.

---

## 9. Görev teslimi (her üyenin kendi branch'i)

Her üyenin adına bir branch var: `uye/<adin>` (örn. `uye/ahmet-yilmaz`).
Görevlerini **sadece kendi branch'ine** yüklersin, `gorevler/<adin>/RAPOR.md`
dosyasına yazarak. Sonra GitHub'da Pull Request açıp inceleme istersin.
`main`'e asla push yapılmaz.

Adım adım anlatım: **[KATKI_REHBERI.md](KATKI_REHBERI.md)**
