#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""p2_sdf_varyant.py — P2 rastgele-yerleşim test parkurları üretici (F0 aracı).

Güvenlik-zarfı planının "100 testte 100 başarı" hedefi, engel dubaları her
seferinde FARKLI yerlere konarak test edilmeli. Bu script aktif P2 dünyasından
(sydney_regatta_parkur_yeni.sdf) BULGU-HEDEFLİ varyantlar + rastgele dizilişler
üretir. Turuncu kenar (duvar) dizilimi korunur (koridor aynı), yalnız sarı
engeller (parkur2_orta_*) taşınır/eklenir — dargenislik varyantı hariç.

VARYANTLAR (bulgu-hedefli, deterministik):
  cift4m      — iki sarı 4.0m arayla (harita 4.8m absorb kör-noktası testi)
  duvardibi   — sarı, güney duvarının 1.8m dibinde (gate/duvar çatışması testi)
  apeks       — sarı, koridorun en keskin kıvrım noktasında centerline üstünde
  gn5onu      — GN5'e 8m kala ek sarı, merkezden +2m kaçık (GN5 yakalama testi)
  dargenislik — orta segmentte koridor genişliği ×0.6 (değişken-genişlik testi)

RASTGELE DİZİLİŞ (F11 kampanyası):
  --rastgele SEED   tüm sarıları koridor içinde rastgele dağıtır (min ara 7m,
                    duvara min 3m). Aynı SEED = aynı diziliş (tekrarlanabilir).

KULLANIM:
  python3 scripts/p2_sdf_varyant.py                # 5 bulgu-hedefli varyant
  python3 scripts/p2_sdf_varyant.py --rastgele 42  # + rastgele diziliş (seed 42)
  ./baslat2_p2.sh sdf_varyantlar/varyant_cift4m.sdf   # varyantla sim başlat
"""
import json
import math
import os
import random
import re
import sys

KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
KAYNAK_SDF = os.path.join(KOK, 'sydney_regatta_parkur_yeni.sdf')
CIKTI_DIR = os.path.join(KOK, 'sdf_varyantlar')
WP_JSON = os.path.join(KOK, 'gn_waypoints.json')

LAT0, LON0, M_DEG = -33.724223, 150.679736, 111319.49

MODEL_RE = re.compile(
    r'(<model name="(parkur2_(?:kenar|orta)_\d+)">\s*<pose>'
    r'([-\d.]+)\s+([-\d.]+)([^<]*)</pose>.*?</model>)', re.S)


def gn_noktalar():
    wps = json.load(open(WP_JSON))
    ad = {w['isim']: w for w in wps}
    def enu(w):
        return ((w['lon'] - LON0) * M_DEG * math.cos(math.radians(LAT0)),
                (w['lat'] - LAT0) * M_DEG)
    return enu(ad['GN4']), enu(ad['GN5'])


class Parkur:
    """Aktif SDF + GN4→GN5 eksen frame'i (along s, lateral l; l>0 = kuzey yanı)."""

    def __init__(self):
        self.sdf = open(KAYNAK_SDF).read()
        self.gn4, self.gn5 = gn_noktalar()
        dx, dy = self.gn5[0] - self.gn4[0], self.gn5[1] - self.gn4[1]
        L = math.hypot(dx, dy)
        self.ux, self.uy = dx / L, dy / L          # eksen birim vektörü
        self.L = L
        self.modeller = {}                          # ad -> (blok, x, y)
        for blok, ad, x, y, _ in MODEL_RE.findall(self.sdf):
            self.modeller[ad] = (blok, float(x), float(y))
        self.kenar = {a: v for a, v in self.modeller.items() if 'kenar' in a}
        self.orta = {a: v for a, v in self.modeller.items() if 'orta' in a}

    # --- frame dönüşümleri ---
    def sl(self, x, y):
        px, py = x - self.gn4[0], y - self.gn4[1]
        return (px * self.ux + py * self.uy, -px * self.uy + py * self.ux)

    def xy(self, s, l):
        return (self.gn4[0] + s * self.ux - l * self.uy,
                self.gn4[1] + s * self.uy + l * self.ux)

    def duvarlar(self):
        """(s, l) listeleri: kuzey (l>0) ve güney (l<0) duvar dubaları, s-sıralı."""
        kuzey, guney = [], []
        for ad, (_, x, y) in self.kenar.items():
            s, l = self.sl(x, y)
            (kuzey if l > 0 else guney).append((s, l, ad))
        return sorted(kuzey), sorted(guney)

    def duvar_l(self, taraf, s):
        """Verilen s'te duvarın lateral konumu (lineer interpolasyon)."""
        if not taraf:
            return None
        if s <= taraf[0][0]:
            return taraf[0][1]
        for (s0, l0, _), (s1, l1, _) in zip(taraf, taraf[1:]):
            if s0 <= s <= s1:
                w = (s - s0) / max(1e-6, s1 - s0)
                return l0 + w * (l1 - l0)
        return taraf[-1][1]

    def centerline_l(self, s):
        k, g = self.duvarlar()
        lk, lg = self.duvar_l(k, s), self.duvar_l(g, s)
        return (lk + lg) / 2.0

    # --- SDF yazma ---
    def tasi(self, sdf, ad, x, y):
        blok, ex, ey = self.modeller[ad]
        yeni = blok.replace(f'<pose>{blok.split("<pose>")[1].split("</pose>")[0]}</pose>',
                            f'<pose>{x:.3f} {y:.3f} 0.0 0 0 0</pose>', 1)
        return sdf.replace(blok, yeni)

    def klonla(self, sdf, kaynak_ad, yeni_ad, x, y):
        blok, _, _ = self.modeller[kaynak_ad]
        yeni = blok.replace(f'"{kaynak_ad}"', f'"{yeni_ad}"')
        yeni = yeni.replace(f'<pose>{blok.split("<pose>")[1].split("</pose>")[0]}</pose>',
                            f'<pose>{x:.3f} {y:.3f} 0.0 0 0 0</pose>', 1)
        return sdf.replace(blok, blok + '\n        ' + yeni)

    def kaydet(self, sdf, ad, aciklama):
        os.makedirs(CIKTI_DIR, exist_ok=True)
        yol = os.path.join(CIKTI_DIR, ad)
        open(yol, 'w').write(sdf)
        # hızlı doğrulama: model sayısı + XML iyi-biçimlilik
        import xml.etree.ElementTree as ET
        ET.fromstring(sdf)
        n_orta = len(re.findall(r'<model name="parkur2_orta', sdf))
        n_kenar = len(re.findall(r'<model name="parkur2_kenar', sdf))
        print(f"  ✅ {ad:32s} sarı={n_orta} kenar={n_kenar} — {aciklama}")
        return yol


def ana_varyantlar(p):
    print("Bulgu-hedefli varyantlar üretiliyor:")

    # 1) cift4m — orta_5'in 4.0m yanına klon (absorb kör-nokta testi)
    _, x5, y5 = p.modeller['parkur2_orta_5']
    s5, l5 = p.sl(x5, y5)
    ex, ey = p.xy(s5 + 2.4, l5 + 3.2)          # 4.0m euclid ayrım
    sdf = p.klonla(p.sdf, 'parkur2_orta_5', 'parkur2_orta_ek1', ex, ey)
    p.kaydet(sdf, 'varyant_cift4m.sdf',
             'orta_5 yanına 4.0m mesafede ikinci sarı (harita çift-iz testi)')

    # 2) duvardibi — orta_6, GERÇEK bir güney kenar dubasının 1.8m koridor-içine.
    # (Duvar çizgisi yerine fiziksel dubaya göre: hem koridor-modeli duvar
    # mesafesi hem YOLO'da bitişik sarı+turuncu ayrışması test edilir.)
    _, x6, y6 = p.modeller['parkur2_orta_6']
    s6, _ = p.sl(x6, y6)
    _, guney = p.duvarlar()
    sk, lk, kad = min(guney, key=lambda t: abs(t[0] - s6))
    dx, dy = p.xy(sk, lk + 1.8)                 # güneyde l negatif → +1.8 = içeri
    sdf = p.tasi(p.sdf, 'parkur2_orta_6', dx, dy)
    p.kaydet(sdf, 'varyant_duvardibi.sdf',
             f'orta_6, {kad} kenarının 1.8m koridor-içinde (s={sk:.0f}m)')

    # 3) apeks — en keskin kıvrım noktasına centerline üstünde sarı
    k, g = p.duvarlar()
    s_ornek = [s for s in range(15, int(p.L) - 10, 5)]
    cl = [(s, p.centerline_l(s)) for s in s_ornek]
    kivrim = [(abs(cl[i+1][1] - 2*cl[i][1] + cl[i-1][1]), cl[i][0])
              for i in range(1, len(cl) - 1)]
    _, s_apeks = max(kivrim)
    # apekse en yakın sarıyı centerline'a taşı
    yakin = min(p.orta, key=lambda a: abs(p.sl(*p.modeller[a][1:])[0] - s_apeks))
    ax, ay = p.xy(s_apeks, p.centerline_l(s_apeks))
    sdf = p.tasi(p.sdf, yakin, ax, ay)
    p.kaydet(sdf, 'varyant_apeks.sdf',
             f'{yakin} en keskin kıvrımda (s={s_apeks:.0f}m) centerline üstünde')

    # 4) gn5onu — GN5'e 8m kala, merkezden +2m kaçık EK sarı
    s_gn5 = p.L
    gx, gy = p.xy(s_gn5 - 8.0, p.centerline_l(s_gn5 - 8.0) + 2.0)
    sdf = p.klonla(p.sdf, 'parkur2_orta_1', 'parkur2_orta_ek2', gx, gy)
    p.kaydet(sdf, 'varyant_gn5onu.sdf',
             'GN5-8m noktasında ek sarı, merkez+2m (GN5 yakalama testi). '
             'NOT: taban dünyada orta_11 ZATEN GN5 üstünde — bu varyant ikisini birleştirir')

    # 5) dargenislik — s∈[75,120] segmentinde koridor ×0.6
    sdf = p.sdf
    for ad, (_, x, y) in p.kenar.items():
        s, l = p.sl(x, y)
        if 75.0 <= s <= 120.0:
            lc = p.centerline_l(s)
            nx, ny = p.xy(s, lc + (l - lc) * 0.6)
            sdf = p.tasi(sdf, ad, nx, ny)
    p.kaydet(sdf, 'varyant_dargenislik.sdf',
             's=75-120m segmentinde koridor genişliği ×0.6 (değişken-genişlik testi)')


def rastgele_varyant(p, seed):
    rng = random.Random(seed)
    k, g = p.duvarlar()
    yerler = []
    deneme = 0
    while len(yerler) < len(p.orta) and deneme < 4000:
        deneme += 1
        s = rng.uniform(15.0, p.L - 6.0)
        lk, lg = p.duvar_l(k, s), p.duvar_l(g, s)
        lo, hi = lg + 3.0, lk - 3.0                 # duvara min 3m
        if hi - lo < 1.0:
            continue
        l = rng.uniform(lo, hi)
        x, y = p.xy(s, l)
        if all(math.hypot(x - px, y - py) >= 7.0 for px, py in yerler):
            yerler.append((x, y))
    if len(yerler) < len(p.orta):
        raise SystemExit(f"HATA: seed {seed} için yeterli yer bulunamadı")
    sdf = p.sdf
    for (ad, _), (x, y) in zip(sorted(p.orta.items()), yerler):
        sdf = p.tasi(sdf, ad, x, y)
    p.kaydet(sdf, f'varyant_rastgele_{seed}.sdf',
             f'{len(yerler)} sarı rastgele diziliş (seed={seed}, min ara 7m, duvara min 3m)')


def main():
    p = Parkur()
    print(f"Kaynak: {KAYNAK_SDF}")
    print(f"GN4=({p.gn4[0]:.1f},{p.gn4[1]:.1f})  GN5=({p.gn5[0]:.1f},{p.gn5[1]:.1f})  "
          f"koridor uzunluğu={p.L:.0f}m  kenar={len(p.kenar)}  sarı={len(p.orta)}")
    if '--rastgele' in sys.argv:
        seed = int(sys.argv[sys.argv.index('--rastgele') + 1])
        rastgele_varyant(p, seed)
    else:
        ana_varyantlar(p)
    print(f"\nBaşlatma: ./baslat2_p2.sh {os.path.relpath(CIKTI_DIR, KOK)}/varyant_X.sdf")


if __name__ == '__main__':
    main()
