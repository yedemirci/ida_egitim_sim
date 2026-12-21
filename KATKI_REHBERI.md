# Görev Teslim Rehberi

Herkesin **kendi adına bir branch'i** var: `uye/<adin>` (örn. `uye/ahmet-yilmaz`).
Görevini sadece kendi branch'ine yüklersin. `main` branch'i takım liderinindir;
oraya **asla** push yapma.

---

## 1. İlk sefer: kendi branch'ine geç (bir kez)

```bash
cd ~/ida_egitim_sim
git fetch origin
git switch uye/<adin>          # örn: git switch uye/ahmet-yilmaz
```

Branch'inde seni bekleyen bir klasör var: `gorevler/<adin>/RAPOR.md`.
Görevini bu dosyaya yazacaksın.

**Kontrol:** `git branch --show-current` komutu kendi branch adını yazmalı.
Her çalışmaya başlamadan önce buna bak.

---

## 2. Görevini yap ve kaydet

- Raporu doldur: `gorevler/<adin>/RAPOR.md`
- Bir koşunun ölçümünü eklemek istersen CSV'yi kendi klasörüne kopyala:
  ```bash
  cp logs/p2dbg_<tarih>.csv gorevler/<adin>/
  ```
  (`logs/` klasörü git'e gitmez; dosyayı kendi klasörüne kopyalaman gerekir.)
- Kod veya parametre (`config/*.yaml`) değiştirdiysen o dosyalar da branch'inde kalır.
  Ne değiştirdiğini ve neden değiştirdiğini RAPOR.md'ye yaz.

---

## 3. GitHub'a yükle

```bash
git add gorevler/<adin>/            # + değiştirdiğin başka dosyalar varsa onlar
git commit -m "Görev 1: kısa açıklama"
git push
```

İlk `push`'ta GitHub kullanıcı adı ve şifre sorar. **Şifre yerine token** girilir
(hesap şifren çalışmaz). Token'ı takım liderinden nasıl alacağını öğren veya
GitHub → Settings → Developer settings → Personal access tokens'tan oluştur.

---

## 4. İnceleme iste (Pull Request)

GitHub'da repo sayfasına gir. Üstte **"Compare & pull request"** butonu çıkar
(çıkmazsa: **Pull requests → New pull request**, sol: `main`, sağ: `uye/<adin>`).

- Başlık: `Görev 1 — <adin>`
- Açıklamadaki şablonu doldur → **Create pull request**

Takım lideri inceleyip yorum yazar. Düzeltme istenirse aynı branch'te düzeltip
tekrar `git push` yap; PR kendiliğinden güncellenir. **PR'ı kendin birleştirme
(merge)**; bunu sadece takım lideri yapar.

---

## 5. Kurallar

1. Sadece **kendi** branch'inde çalış. `main`'e push yapma, başkasının branch'ine dokunma.
2. Her çalışmaya başlarken `git branch --show-current` ile nerede olduğuna bak.
3. Takım lideri `main`'i güncellerse kendi branch'ine almak için:
   ```bash
   git fetch origin
   git merge origin/main
   ```
4. Bir şey ters giderse (yanlış branch'e commit, çakışma vb.) panik yapma,
   hiçbir şeyi silmeden takım liderine yaz.

---

## Sık karşılaşılanlar

| Belirti | Çözüm |
|---|---|
| `git switch` "invalid reference" diyor | Önce `git fetch origin` yap; hâlâ yoksa branch'in açılmamıştır, liderine sor |
| `push` "Permission denied / 403" diyor | GitHub hesabın repoya eklenmemiş; liderine kullanıcı adını ver |
| `push` "Password authentication is not supported" | Şifre değil token girmelisin (bkz. 3. adım) |
| Yanlışlıkla `main`'de çalıştım | Commit etmediysen: `git switch uye/<adin>` değişikliklerinle birlikte geçer. Ettiysen liderine yaz |
