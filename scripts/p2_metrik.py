#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""p2_metrik.py — P2 p2dbg CSV'sinden standart kabul metrikleri (F0 aracı).

Güvenlik-zarfı faz planının (P2_ZARF_PLANI.md) her fazı bu metriklerle kabul
edilir. Taban-bant protokolü: her yeni koşu, v3.9 taban bandına karşı denetlenir
— bant ihlali = fazda dur, bayrağı kapat, yeniden tasarla.

KULLANIM:
    python3 scripts/p2_metrik.py logs/p2dbg_XXXX.csv
    python3 scripts/p2_metrik.py logs/p2dbg_XXXX.csv --taban logs/p2dbg_20260630_231346.csv
    python3 scripts/p2_metrik.py logs/p2dbg_XXXX.csv --bant          # taban-bant denetimi (çıkış kodu 1 = ihlal)

TABAN (v3.9 sakin su, 20260630_231346): ilerleme ~167m, min d_minY 3.08m,
mod-geçiş 17, 0 tick d_minY<2.5.
"""
import csv
import math
import sys

# Taban-bant eşikleri (sakin su; P2_ZARF_PLANI.md "süreç kuralı")
BANT_ILERLEME_M = 160.0     # koşu ilerlemesi en az
BANT_CARPMA_M = 2.5         # bu mesafenin altına inen tick sayısı 0 olmalı
BANT_HEAD_OSC_DEG = 3.5     # tick-başı heading değişimi std üst sınırı

M_DEG = 111319.49


def _f(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def _norm180(a):
    while a > 180.0:
        a -= 360.0
    while a < -180.0:
        a += 360.0
    return a


def _pctl(sorted_vals, p):
    if not sorted_vals:
        return None
    k = max(0, min(len(sorted_vals) - 1, int(round(p / 100.0 * (len(sorted_vals) - 1)))))
    return sorted_vals[k]


def oku(path):
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise SystemExit(f"HATA: {path} boş")
    return rows


def analiz(path):
    rows = oku(path)
    m = {'dosya': path, 'tick': len(rows)}

    t0, t1 = _f(rows[0]['t']), _f(rows[-1]['t'])
    m['sure_s'] = round(t1 - t0, 1) if (t0 is not None and t1 is not None) else None

    # --- İlerleme (E/N, ilk satıra göre; raporlardaki "E=167" ile aynı tanım) ---
    lat0, lon0 = _f(rows[0]['lat']), _f(rows[0]['lon'])
    cosl = math.cos(math.radians(lat0))
    E = [(_f(r['lon']) - lon0) * M_DEG * cosl for r in rows if _f(r['lon']) is not None]
    N = [(_f(r['lat']) - lat0) * M_DEG for r in rows if _f(r['lat']) is not None]
    m['ilerleme_m'] = round(max(E), 1) if E else None
    m['son_E_m'] = round(E[-1], 1) if E else None
    m['N_aralik_m'] = round(max(N) - min(N), 1) if N else None

    # --- Sarı clearance ---
    dmin = [_f(r['d_minY']) for r in rows]
    dmin = [d for d in dmin if d is not None]
    m['d_minY_min'] = round(min(dmin), 2) if dmin else None
    m['tick_d_lt_2.5'] = sum(1 for d in dmin if d < BANT_CARPMA_M)
    m['tick_d_lt_3.3'] = sum(1 for d in dmin if d < 3.3)

    # --- Modlar (pivot fazları tek 'pivot' modu sayılır — modsw ile tutarlı) ---
    modlar = [(r.get('mode') or '').split(':')[0] for r in rows]
    m['mod_dagilimi'] = {md: modlar.count(md) for md in sorted(set(modlar)) if md}
    gecis = 0
    gecis_idx = []
    for i in range(1, len(modlar)):
        if modlar[i] and modlar[i - 1] and modlar[i] != modlar[i - 1]:
            gecis += 1
            gecis_idx.append(i)
    m['mod_gecis'] = gecis

    # --- Setpoint süreklilik (|Δsetp|; geçiş-tick'i ayrı raporlanır) ---
    dsetp_all, dsetp_gecis = [], []
    prev = None
    for i, r in enumerate(rows):
        s = _f(r.get('setp'))
        if s is not None and prev is not None:
            d = abs(_norm180(s - prev[1]))
            if i - prev[0] <= 3:            # uzun boşluklar (pivot) karşılaştırılmaz
                dsetp_all.append(d)
                if i in gecis_idx or (i - 1) in gecis_idx:
                    dsetp_gecis.append(d)
        if s is not None:
            prev = (i, s)
    sa = sorted(dsetp_all)
    m['dsetp_p95'] = round(_pctl(sa, 95), 1) if sa else None
    m['dsetp_max'] = round(sa[-1], 1) if sa else None
    m['dsetp_gecis_max'] = round(max(dsetp_gecis), 1) if dsetp_gecis else None

    # --- Heading osilasyonu (tick-başı Δhead std) ---
    dh = []
    for i in range(1, len(rows)):
        h1, h0 = _f(rows[i].get('head')), _f(rows[i - 1].get('head'))
        if h1 is not None and h0 is not None:
            dh.append(_norm180(h1 - h0))
    if dh:
        mu = sum(dh) / len(dh)
        m['head_osc_std'] = round(math.sqrt(sum((x - mu) ** 2 for x in dh) / len(dh)), 2)
    else:
        m['head_osc_std'] = None

    # --- Motor / doygunluk ---
    turns = [_f(r.get('turn')) for r in rows]
    turns = [t for t in turns if t is not None]
    m['turn_doygun_pct'] = round(100.0 * sum(1 for t in turns if abs(t) >= 690) / len(turns), 1) if turns else None
    dL = []
    prevL = None
    for r in rows:
        L = _f(r.get('L'))
        if L is not None and prevL is not None:
            dL.append(abs(L - prevL))
        if L is not None:
            prevL = L
    sdL = sorted(dL)
    m['dL_p95'] = round(_pctl(sdL, 95), 0) if sdL else None
    m['dL_max'] = round(sdL[-1], 0) if sdL else None
    speeds = [_f(r.get('speed')) for r in rows]
    speeds = [s for s in speeds if s is not None]
    m['speed_min_pct'] = round(100.0 * sum(1 for s in speeds if s <= 121) / len(speeds), 1) if speeds else None

    # --- Duvar / koridor ---
    wc = [_f(r.get('wall_clr')) for r in rows]
    wc = [w for w in wc if w is not None]
    swc = sorted(wc)
    m['wall_clr_min'] = round(swc[0], 2) if swc else None
    m['wall_clr_p5'] = round(_pctl(swc, 5), 2) if swc else None
    xt = [_f(r.get('xt')) for r in rows]
    xt = [x for x in xt if x is not None]
    m['xt_ort'] = round(sum(xt) / len(xt), 2) if xt else None
    m['xt_abs_ort'] = round(sum(abs(x) for x in xt) / len(xt), 2) if xt else None

    # --- Pivot episodları ---
    # Süre = SON pivot satırının t'si − ilk pivot satırının t'si. (Eskiden bir
    # sonraki pivot-dışı satır kullanılıyordu → araya giren REVERSE boşluğu
    # episoda sayılıp 4.4s'lik pivotu 11.8s gösteriyordu.)
    epis, aktif, bas_t, son_t = [], False, None, None
    for r, md in zip(rows, modlar):
        t = _f(r['t'])
        if md == 'pivot':
            if not aktif:
                aktif, bas_t = True, t
            son_t = t
        elif aktif:
            aktif = False
            if bas_t is not None and son_t is not None:
                epis.append(son_t - bas_t)
    if aktif and bas_t is not None and son_t is not None:
        epis.append(son_t - bas_t)
    m['pivot_episod'] = len(epis)
    m['pivot_maks_s'] = round(max(epis), 1) if epis else 0.0

    # --- F0 kolonları (varsa) ---
    if 'gate_n' in rows[-1]:
        gn = [_f(r.get('gate_n')) for r in rows]
        gn = [g for g in gn if g is not None]
        m['gate_n_son'] = int(gn[-1]) if gn else None
    for c in ('gps_age', 'imu_age', 'cam_age'):
        if c in rows[-1]:
            v = [_f(r.get(c)) for r in rows]
            v = [x for x in v if x is not None]
            m[c + '_maks'] = round(max(v), 2) if v else None
    if 'cog_err' in rows[-1]:
        ce = [_f(r.get('cog_err')) for r in rows]
        ce = [x for x in ce if x is not None]
        m['cog_err_abs_ort'] = round(sum(abs(x) for x in ce) / len(ce), 1) if ce else None
        # F8 crab-FF karar metriği: İŞARETLİ ortalama, yalnız DÜZ segment
        # (|Δhead|<0.1°/tick). Dönüş yan-kayması (±15°, işareti dönüşle değişir)
        # burada elenir; kalıcı rüzgar/akıntı driftı tek-işaretli kalır.
        duz = []
        for i in range(1, len(rows)):
            x = _f(rows[i].get('cog_err'))
            h1, h0 = _f(rows[i].get('head')), _f(rows[i - 1].get('head'))
            if x is not None and h1 is not None and h0 is not None \
                    and abs(_norm180(h1 - h0)) < 0.1:
                duz.append(x)
        m['cog_duz_isaretli'] = round(sum(duz) / len(duz), 1) if duz else None
    for c in ('hstop', 'abeam', 'veto'):
        if c in rows[-1]:
            v = [_f(r.get(c)) for r in rows]
            m[c + '_tick'] = int(sum(x for x in v if x))

    return m


def yazdir(m, baslik):
    print(f"\n=== {baslik}: {m['dosya']} ===")
    sira = ['tick', 'sure_s', 'ilerleme_m', 'son_E_m', 'N_aralik_m',
            'd_minY_min', 'tick_d_lt_2.5', 'tick_d_lt_3.3',
            'mod_dagilimi', 'mod_gecis', 'dsetp_p95', 'dsetp_max',
            'dsetp_gecis_max', 'head_osc_std', 'turn_doygun_pct',
            'dL_p95', 'dL_max', 'speed_min_pct', 'wall_clr_min', 'wall_clr_p5',
            'xt_ort', 'xt_abs_ort', 'pivot_episod', 'pivot_maks_s']
    sira += [k for k in m if k not in sira and k != 'dosya']
    for k in sira:
        if k in m:
            print(f"  {k:18s} = {m[k]}")


def bant_denetim(m, taban=None):
    """Taban-bant protokolü (P2_ZARF_PLANI.md). Dönen liste boşsa geçti."""
    ihlaller = []
    if m['ilerleme_m'] is not None and m['ilerleme_m'] < BANT_ILERLEME_M:
        ihlaller.append(f"ilerleme {m['ilerleme_m']}m < {BANT_ILERLEME_M}m")
    if m['tick_d_lt_2.5'] > 0:
        ihlaller.append(f"d_minY<{BANT_CARPMA_M} tick = {m['tick_d_lt_2.5']} (0 olmalı)")
    if m['head_osc_std'] is not None and m['head_osc_std'] > BANT_HEAD_OSC_DEG:
        ihlaller.append(f"head_osc_std {m['head_osc_std']}° > {BANT_HEAD_OSC_DEG}°")
    if taban is not None and taban.get('mod_gecis'):
        if m['mod_gecis'] > taban['mod_gecis'] * 1.2:
            ihlaller.append(
                f"mod_gecis {m['mod_gecis']} > taban({taban['mod_gecis']})×1.2")
    return ihlaller


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    if not args:
        raise SystemExit(__doc__)
    taban_path = None
    if '--taban' in sys.argv:
        taban_path = sys.argv[sys.argv.index('--taban') + 1]
    m = analiz(args[0])
    yazdir(m, 'KOŞU')
    taban = None
    if taban_path:
        taban = analiz(taban_path)
        yazdir(taban, 'TABAN')
    if '--bant' in sys.argv or taban_path:
        ihlaller = bant_denetim(m, taban)
        print("\n=== TABAN-BANT DENETİMİ ===")
        if ihlaller:
            for i in ihlaller:
                print(f"  ❌ {i}")
            print("  SONUÇ: BANT İHLALİ — fazda dur, bayrağı kapat, yeniden tasarla.")
            sys.exit(1)
        print("  ✅ Bant içi — faz kabul kriterlerine geçilebilir.")


if __name__ == '__main__':
    main()
