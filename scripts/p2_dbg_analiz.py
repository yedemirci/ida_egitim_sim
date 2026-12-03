#!/usr/bin/env python3
"""P2 DEBUG NOKTA-ATIŞI ANALİZ — gorev1_otonom.py'nin yazdığı logs/p2dbg_*.csv'yi
okuyup HER engel-kaçınma hatasını zaman damgasıyla işaretler.

Amaç: kullanıcı sim'i koşup FOTO atınca, fotonun saatini (dosya adı:
"... 2026-06-29 14-36-52.png" → 14-36-52) bu araca verip O ANDAKİ teknenin TAM
kararını (mode, hangi duba, clearance, gate, setpoint, pivot fazı...) görmek →
tahmin yok, kök-neden nokta atışı.

KULLANIM:
  python3 scripts/p2_dbg_analiz.py                 # en yeni p2dbg + tüm olay zaman çizelgesi
  python3 scripts/p2_dbg_analiz.py 14-36-52        # o foto-saatindeki ±3s pencere (TAM durum)
  python3 scripts/p2_dbg_analiz.py <dosya.csv> 14-36-52

Olay tespiti:
  • SIYIRMA/ÇARPMA  : d_minY < 2.5m (çarpma) / < 3.3m (yakın) — sarı dubaya min mesafe
  • PIVOT HOVER     : pivot fazında engel koridor-ileri (piv_bfwd) İLERLEMİYOR (takılma)
  • GEÇ SLALOM      : tehdit (bid) var ama mode='normal' (offset-şerit GEÇ devreye girdi)
  • DUVAR YAKINI    : wall_clr < 1.5m (koridor kenarına tehlikeli yakın)
  • MODE GEÇİŞ      : serit↔pivot↔normal değişimleri (titreme/stutter görünür)
"""
import csv
import math
import os
import sys
import time
import glob

GN4 = (-33.72089898531392, 150.67069168750734)  # P2 başlangıç (E,N referansı)
M = 111000.0
COSL = math.cos(math.radians(GN4[0]))


def enu(lat, lon):
    return ((lon - GN4[1]) * M * COSL, (lat - GN4[0]) * M)


def hhmmss(epoch):
    lt = time.localtime(epoch)
    return f"{lt.tm_hour:02d}-{lt.tm_min:02d}-{lt.tm_sec:02d}"


def f(row, key, default=None):
    v = row.get(key, '')
    if v == '' or v is None:
        return default
    try:
        return float(v)
    except ValueError:
        return v


def en_yeni_csv():
    fs = glob.glob('logs/p2dbg_*.csv')
    if not fs:
        sys.exit("HATA: logs/p2dbg_*.csv yok. Önce ./start.sh sim p2 ile koş.")
    return max(fs, key=os.path.getmtime)


# Eski 14-kolon (v3.6) → yeni 26-kolon (v3.6b) takma-ad eşlemesi (geriye uyum).
_ALIAS = {'head_deg': 'head', 'setp_deg': 'setp', 'buoy': 'bid', 'd_near': 'd_thr'}


def yukle(path):
    rows = list(csv.DictReader(open(path)))
    if not rows:
        sys.exit(f"HATA: {path} boş.")
    eski = any(k in rows[0] for k in _ALIAS)
    if eski:
        print("# (eski 14-kolon p2dbg formatı algılandı → takma-adlarla uyumlandı; "
              "d_minY yok, d_thr clearance vekili olarak kullanılır)")
        for r in rows:
            for k, v in _ALIAS.items():
                if k in r and not r.get(v):
                    r[v] = r[k]
            # eski 'LR' = "L/R" birleşik → ayır
            if 'LR' in r and r['LR'] and not r.get('L'):
                parts = str(r['LR']).split('/')
                if len(parts) == 2:
                    r['L'], r['R'] = parts[0], parts[1]
            # eski formatta d_minY yok → d_thr'yi vekil yap (en yakın tehdit mesafesi)
            if not r.get('d_minY') and r.get('d_thr'):
                r['d_minY'] = r['d_thr']
    return rows


def pencere(rows, hms):
    """Foto-saatindeki (HH-MM-SS) ±3s teknenin TAM durumunu dök."""
    hedef = None
    for r in rows:
        t = f(r, 't')
        if t and hhmmss(t) == hms:
            hedef = t
            break
    if hedef is None:
        print(f"⚠ {hms} için tam eşleşme yok; en yakın saniyeyi arıyorum...")
        # saatten saniyeye çevirip en yakını bul
        try:
            hh, mm, ss = (int(x) for x in hms.split('-'))
        except ValueError:
            sys.exit(f"Saat formatı HH-MM-SS olmalı (ör. 14-36-52), verilen: {hms}")
        best = min(rows, key=lambda r: abs((lambda lt: lt.tm_hour * 3600 + lt.tm_min * 60 + lt.tm_sec)(
            time.localtime(f(r, 't') or 0)) - (hh * 3600 + mm * 60 + ss)) if f(r, 't') else 9e9)
        hedef = f(best, 't')
    print(f"\n=== {hms} (≈{hhmmss(hedef)}) ANINDA TEKNE DURUMU (±3s) ===")
    hdr = f"{'saat':>9} {'E':>6} {'N':>6} {'mode':>11} {'duba':>4} {'fwd_e':>6} " \
          f"{'lat_h':>6} {'d_minY':>6} {'gate':>6} {'lane':>4} {'setp':>6} {'cross':>6} " \
          f"{'wall':>5} {'pivErr':>6} {'pivFwd':>6} {'spd':>4} {'L/R':>9}"
    print(hdr)
    for r in rows:
        t = f(r, 't')
        if t is None or abs(t - hedef) > 3.0:
            continue
        e, n = enu(f(r, 'lat', 0), f(r, 'lon', 0))
        print(f"{hhmmss(t):>9} {e:6.1f} {n:6.1f} {str(r.get('mode','')):>11} "
              f"{str(r.get('bid','')):>4} {_g(r,'fwd_e'):>6} {_g(r,'lat_h'):>6} "
              f"{_g(r,'d_minY'):>6} {_g(r,'gate_lat_e'):>6} {str(r.get('lane','')):>4} "
              f"{_g(r,'setp'):>6} {_g(r,'cross'):>6} {_g(r,'wall_clr'):>5} "
              f"{_g(r,'piv_hderr'):>6} {_g(r,'piv_bfwd'):>6} {_g(r,'speed'):>4} "
              f"{str(r.get('L',''))+'/'+str(r.get('R','')):>9}")


def _g(r, k):
    v = r.get(k, '')
    return v if v != '' else '-'


def olaylar(rows):
    """Tüm hata olaylarını zaman damgasıyla işaretle."""
    print(f"\n=== OLAY ZAMAN ÇİZELGESİ ({len(rows)} tick) ===")
    t0 = f(rows[0], 't') or 0
    son_mode = None
    siyirma = []
    yakin = []
    pivot_bas = None
    pivot_fwd_bas = None
    gec_slalom = []
    duvar = []
    for i, r in enumerate(rows):
        t = f(r, 't')
        if t is None:
            continue
        rel = t - t0
        mode = r.get('mode', '')
        dmy = f(r, 'd_minY')
        bid = r.get('bid', '')
        fwd_e = f(r, 'fwd_e')
        wall = f(r, 'wall_clr')
        piv_bfwd = f(r, 'piv_bfwd')

        # SIYIRMA/ÇARPMA
        if dmy is not None:
            if dmy < 2.5:
                siyirma.append((t, rel, dmy, bid, mode))
            elif dmy < 3.3:
                yakin.append((t, rel, dmy, bid, mode))
        # DUVAR YAKINI
        if wall is not None and wall < 1.5:
            duvar.append((t, rel, wall, mode))
        # GEÇ SLALOM: tehdit yakın (fwd_e<10) ama hâlâ normal mod (şerit devreye girmemiş)
        if bid != '' and fwd_e is not None and fwd_e < 9.0 and mode == 'normal':
            gec_slalom.append((t, rel, bid, fwd_e))
        # MODE GEÇİŞ
        if mode != son_mode:
            print(f"  [{hhmmss(t)}] t+{rel:6.1f}s  MODE {son_mode} → {mode}"
                  f"  (duba={bid or '-'} fwd_e={_g(r,'fwd_e')} d_minY={_g(r,'d_minY')})")
            son_mode = mode
        # PIVOT HOVER tespiti: pivot fazında engel koridor-ileri ilerlemiyor
        if mode.startswith('pivot'):
            if pivot_bas is None:
                pivot_bas = (t, rel, piv_bfwd)
                pivot_fwd_bas = piv_bfwd
        else:
            if pivot_bas is not None:
                sure = t - pivot_bas[0]
                ilerleme = (pivot_fwd_bas - piv_bfwd) if (pivot_fwd_bas is not None and piv_bfwd is not None) else None
                # önceki tick'in piv_bfwd'ını kullan
                pivot_bas = None

    # Pivot episodlarını ayrı tara (hover = uzun süre + az ilerleme)
    print("\n--- PIVOT EPİSODLARI (hover/stutter tespiti) ---")
    ep = []
    cur = None
    for r in rows:
        t = f(r, 't')
        if t is None:
            continue
        if r.get('mode', '').startswith('pivot'):
            pb = f(r, 'piv_bfwd')
            if cur is None:
                cur = {'t0': t, 'bfwd0': pb, 'bfwd_min': pb, 'n': 0}
            cur['n'] += 1
            if pb is not None:
                cur['bfwd_min'] = min(cur['bfwd_min'], pb) if cur['bfwd_min'] is not None else pb
                cur['bfwd_last'] = pb
        else:
            if cur is not None:
                cur['t1'] = t
                ep.append(cur)
                cur = None
    if cur is not None:
        cur['t1'] = f(rows[-1], 't')
        ep.append(cur)
    if not ep:
        print("  (pivot tetiklenmedi)")
    for e in ep:
        sure = (e.get('t1', e['t0']) - e['t0'])
        b0 = e.get('bfwd0'); bl = e.get('bfwd_last')
        ilerle = (b0 - bl) if (b0 is not None and bl is not None) else None
        flag = ""
        if sure > 4.0 and (ilerle is None or ilerle < 1.0):
            flag = "  *** HOVER! (uzun süre, engel geçilmedi)"
        print(f"  [{hhmmss(e['t0'])}] süre={sure:4.1f}s tick={e['n']:3d} "
              f"engel_ilerleme={ilerle if ilerle is not None else '?'}m{flag}")

    print("\n--- SIYIRMA / ÇARPMA (sarı dubaya min mesafe) ---")
    if not siyirma and not yakin:
        print("  ✅ Hiçbir sarı dubaya <3.3m yaklaşılmadı (clearance iyi)")
    # tekrarları sıkıştır (ardışık aynı buoy)
    def sikistir(lst):
        out = []
        for t, rel, d, bid, mode in lst:
            if out and out[-1][3] == bid and t - out[-1][0] < 8:
                if d < out[-1][2]:
                    out[-1] = (out[-1][0], out[-1][1], d, bid, mode)
            else:
                out.append([t, rel, d, bid, mode])
        return out
    for t, rel, d, bid, mode in sikistir(siyirma):
        print(f"  [{hhmmss(t)}] t+{rel:6.1f}s  *** ÇARPMA d_minY={d:.1f}m  duba≈{bid} mode={mode}")
    for t, rel, d, bid, mode in sikistir(yakin):
        print(f"  [{hhmmss(t)}] t+{rel:6.1f}s  ~ yakın   d_minY={d:.1f}m  duba≈{bid} mode={mode}")

    if duvar:
        print("\n--- DUVAR YAKINI (wall_clr<1.5m) ---")
        for t, rel, w, mode in duvar[:20]:
            print(f"  [{hhmmss(t)}] t+{rel:6.1f}s  duvar={w:.1f}m mode={mode}")

    if gec_slalom:
        print("\n--- GEÇ SLALOM (tehdit <9m ama mode=normal, şerit geç) ---")
        # ilk birkaç örnek
        seen = set()
        for t, rel, bid, fwd_e in gec_slalom:
            if bid in seen:
                continue
            seen.add(bid)
            print(f"  [{hhmmss(t)}] duba={bid} fwd_e={fwd_e:.1f}m hâlâ NORMAL mod")


def ozet(rows):
    t0 = f(rows[0], 't') or 0
    t1 = f(rows[-1], 't') or 0
    e0, n0 = enu(f(rows[0], 'lat', 0), f(rows[0], 'lon', 0))
    e1, n1 = enu(f(rows[-1], 'lat', 0), f(rows[-1], 'lon', 0))
    modes = {}
    dmin = 9e9
    for r in rows:
        m = r.get('mode', '')
        modes[m] = modes.get(m, 0) + 1
        d = f(r, 'd_minY')
        if d is not None:
            dmin = min(dmin, d)
    print("=" * 78)
    print(f"P2 DEBUG: {len(rows)} tick, süre {t1-t0:.0f}s, "
          f"E {e0:.0f}→{e1:.0f}m (GN5≈185m), N son {n1:.0f}m")
    print(f"Mode dağılımı: " + "  ".join(f"{k}={v}" for k, v in sorted(modes.items())))
    print(f"GENEL min sarı-duba mesafesi: {dmin:.1f}m "
          f"({'✗ ÇARPMA' if dmin<2.5 else ('~ yakın' if dmin<3.3 else '✅ güvenli')})")


def main():
    args = [a for a in sys.argv[1:]]
    csv_path = None
    hms = None
    for a in args:
        if a.endswith('.csv'):
            csv_path = a
        elif '-' in a and len(a.split('-')) == 3:
            hms = a
    if csv_path is None:
        csv_path = en_yeni_csv()
    print(f"# Dosya: {csv_path}")
    rows = yukle(csv_path)
    ozet(rows)
    if hms:
        pencere(rows, hms)
    else:
        olaylar(rows)
        print("\nİPUCU: bir fotonun saatini ver → o anki tam durum:")
        print(f"  python3 scripts/p2_dbg_analiz.py {os.path.basename(csv_path)} 14-36-52")


if __name__ == "__main__":
    main()
