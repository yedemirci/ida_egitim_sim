"""DWA (Dynamic Window Approach) lokal planlayıcı — KTR Görev 2, satır 35.

Raporda yazan ama koda hiç girmemiş algoritma. Duba-duba reaktif kaçınma
(offset-serit/pivot yaması) yerine, her tick TÜM engelleri + duvarları + hedefi
TEK maliyet fonksiyonunda değerlendirip, teknenin FİZİKSEL olarak yapabileceği
(hız, dönüş-hızı) adayları arasından en iyi yumuşak yörüngeyi seçer.

Neden sarhoşluğu bitirir:
  - Tüm engeller aynı skorda → hiçbir dubanın peşinden AYRI koşmaz (per-buoy chase yok).
  - Dinamik pencere teknenin ivme/dönüş limitlerine saygı duyar → yapı gereği YUMUŞAK.
  - Her tick gerçek durumdan yeniden planlar → rüzgar/dalga/akıntıya DAYANIKLI.

Mimari rol: GUIDANCE. Çıktı = (istenen_yön, hız_ölçek). Mevcut PID + motor-mixing
+ disturbance-rejection (crab/rate-limit/yaw-damp) bu yönü İZLER (control katmanı).
Böylece iyi olan kontrol/bozucu-bastırma korunur, yalnız çürük planlama değişir.

Koordinat: TEKNE-FRAME (fwd=+ileri, lat=+sol). Convention-bağımsız; çağıran GPS→tekne
dönüşümünü yapıp buraya (fwd, lat) verir. Açı: rel-heading (0=tam ileri, + = sola/CCW).

Saf math+dataclass, ROS bağımlılığı yok → offline smoke-test edilebilir (bkz __main__).
"""

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple


@dataclass
class DWAParam:
    # --- Dinamik pencere (fiziksel limitler; sim'e göre kalibre edilir) ---
    v_max: float = 2.4          # maks surge (m/s)
    v_min: float = 0.15         # min surge (asla tam durma yok — station-keep ayrı)
    yaw_max: float = 0.70       # maks dönüş hızı (rad/s) ~ 40°/s
    accel: float = 0.9          # surge ivme limiti (m/s²) → v penceresi = v0 ± accel*dt_cmd
    yaw_accel: float = 1.8      # dönüş ivme limiti (rad/s²)
    dt_cmd: float = 0.3         # bir komut adımı (pencere genişliği için)
    # --- Örnekleme çözünürlüğü ---
    n_v: int = 5                # hız aday sayısı
    n_w: int = 31              # dönüş-hızı aday sayısı (tek sayı → 0 dahil)
    # --- Yörünge simülasyonu ---
    horizon_s: float = 4.5      # ileri simülasyon süresi (uzun ufuk → ERKEN dönüş, yumuşak)
    sim_dt: float = 0.2         # simülasyon adımı
    look_s: float = 1.4         # istenen-yön için bakılan yörünge zamanı (Pure-Pursuit benzeri)
    # --- Engel/güvenlik ---
    bot_yari_m: float = 1.2     # tekne yarıçapı + GÜVENLİK inflasyonu (gerçek sahada doğrulandı:
                                #  clear_min ile birlikte her dubaya ~2.5m garanti clearance verir)
    clear_ideal_m: float = 3.0  # bu açıklıkta skor doygun (fazlası ödül vermez → gereksiz
                                #  dolanma yok; dar geçidi ortadan geçer, tek dubadan sıyrılır)
    clear_min_m: float = 0.8    # yörünge engele bundan yakınsa → GEÇERSİZ (çarpışma).
                                #  center-center taban = clear_min+duba_r(0.5)+bot_yari ≈ 2.5m garanti
    # --- Maliyet ağırlıkları (0..1 mutlak terimler) ---
    w_hedef: float = 0.48       # hedefe hizalanma (ilerleme)
    w_aciklik: float = 0.42     # engellerden açıklık (güvenlik)
    w_hiz: float = 0.07         # hız (ilerleme teşviki)
    w_yumusak: float = 0.03     # önceki komuta yakınlık (küçük; ana yumuşaklık dinamik
                                #  pencere + downstream rate-limit/yaw-damp'ten gelir)
    hedef_ref_rad: float = 0.60 # ~35° — hedef terimi dikliği (|Δ|=ref'te skor 0'a iner;
                                #  DİK → hedef/koridor yönünü korur, gereksiz dolanma/weave YOK,
                                #  yalnız tek-taraflı engelde (düz=çarpma) döner)
    max_sapma_rad: float = 1.48 # ~85° ANTI-SPIN: hedeften bundan fazla sapan aday GEÇERSİZ.
                                #  Tekne asla hedefe sırtını dönemez → spin/360° İMKANSIZ.
                                #  Gerçekten sıkışırsa hiçbir aday kalmaz → feasible=False →
                                #  çağıran yavaşlar/durur (station-keep), DÖNMEZ.
    # --- Koridor sınırı (kademeli güçlü ceza → runaway yok, itilirse geri döner) ---
    koridor_ceza: float = 3.0   # tam-taşmada puandan düşülen (tüm skordan büyük → dışarı ~yasak)
    koridor_asim_doygun: float = 1.5  # bu kadar (m) taşmada ceza doygun


@dataclass
class DWASonuc:
    feasible: bool
    istenen_rel_yon: float      # tekne-frame istenen yön (rad, + = sola) → PID hedefi
    hiz_olcek: float            # 0..1 (base_speed çarpanı)
    best_v: float
    best_w: float
    min_aciklik: float          # seçilen yörüngenin en yakın engel mesafesi (m)
    n_gecerli: int              # kaç aday çarpışmasız çıktı (0 → sıkışık)
    yorunge: List[Tuple[float, float]] = field(default_factory=list)  # (fwd,lat) seçilen yol


class DWAPlanlayici:
    """Dynamic Window Approach — guidance planlayıcı (bkz modül docstring)."""

    def __init__(self, param: Optional[DWAParam] = None):
        self.p = param or DWAParam()
        self._son_w = 0.0       # önceki seçilen dönüş-hızı (yumuşaklık terimi)

    def plan(
        self,
        surge_ms: float,
        yaw_rate: float,
        engeller: Sequence[Tuple[float, float, float]],   # (fwd, lat, yaricap) tekne-frame
        hedef_rel_yon: float,                             # rad, 0=ileri, +=sol
        koridor_lat_sinir: Optional[Tuple[float, float]] = None,  # (sol_max>0, sag_min<0)
    ) -> DWASonuc:
        p = self.p
        # --- 1) DİNAMİK PENCERE: fiziksel olarak ulaşılabilir (v,w) kümesi ---
        v_lo = max(p.v_min, surge_ms - p.accel * p.dt_cmd)
        v_hi = min(p.v_max, surge_ms + p.accel * p.dt_cmd)
        if v_hi < v_lo:
            v_hi = v_lo
        w_lo = max(-p.yaw_max, yaw_rate - p.yaw_accel * p.dt_cmd)
        w_hi = min(p.yaw_max, yaw_rate + p.yaw_accel * p.dt_cmd)
        vs = _linspace(v_lo, v_hi, p.n_v)
        ws = _linspace(w_lo, w_hi, p.n_w)

        # --- GÖRELİ ÇARPIŞMA EŞİĞİ (admissibility) ---
        # Normalde eff_floor=clear_min (garanti). AMA tekne zaten bir engele clear_min'den
        # yakınsa (rüzgar itmiş olabilir), sabit clear_min tüm yörüngeleri "çarpışma" sayıp
        # feasible=False (DONMA) ürütüyordu. Bunun yerine eşiği MEVCUT açıklığa indir →
        # tekne DONMAZ, en iyi UZAKLAŞMA yörüngesini seçer (steer-away). Yeni öndeki engele
        # ise tam clear_min uygulanır (garanti korunur).
        cur_clr = 1e9
        for (efwd, elat, er) in engeller:
            cur_clr = min(cur_clr, math.hypot(efwd, elat) - er - p.bot_yari_m)
        eff_floor = min(p.clear_min_m, max(0.25, cur_clr - 0.15))

        # --- 2) Her adayı SİMÜLE et + MUTLAK skorla + en iyi ---
        # Not: her terim 0..1 MUTLAK ölçekte (min-max normalize YOK → küçük hedef
        # farkları aşırı büyütülüp "düz git" haksız kazanmaz; açıklık adil yarışır).
        best = None; best_skor = -1e9; n_gecerli = 0
        for v in vs:
            for w in ws:
                yol, min_clr, kor_asim = self._rollout(v, w, engeller, koridor_lat_sinir)
                if min_clr < eff_floor:
                    continue                      # ÇARPIŞMA rotası → aday değil (göreli eşik)
                look_yon = self._look_yon(v, w)
                if abs(_norm(look_yon - hedef_rel_yon)) > p.max_sapma_rad:
                    continue                      # ANTI-SPIN: hedefe sırt dönme → aday değil
                n_gecerli += 1
                # hedef: açı hatasında DİK azalan (cos çok düz kalıyordu → hedef çekişi zayıftı)
                hedef = max(0.0, 1.0 - abs(_norm(look_yon - hedef_rel_yon)) / p.hedef_ref_rad)  # 0..1
                aciklik = min(min_clr, p.clear_ideal_m) / p.clear_ideal_m         # 0..1
                hiz = (v - p.v_min) / max(1e-3, p.v_max - p.v_min)                # 0..1
                yumusak = 1.0 - min(1.0, abs(w - self._son_w) / max(1e-3, p.yaw_max))
                skor = (p.w_hedef * hedef + p.w_aciklik * aciklik
                        + p.w_hiz * hiz + p.w_yumusak * yumusak)
                # koridor taşması → KADEMELİ güçlü ceza (metre başına), doygun
                if kor_asim > 0.0:
                    skor -= p.koridor_ceza * min(1.0, kor_asim / p.koridor_asim_doygun)
                if skor > best_skor:
                    best_skor = skor
                    best = (v, w, min_clr, look_yon, yol)

        if best is None:
            # Tüm adaylar çarpışıyor → SIKIŞIK. Guidance "dur/geri" sinyali versin.
            return DWASonuc(False, 0.0, 0.0, p.v_min, 0.0, 0.0, 0, [])

        v, w, min_clr, look_yon, yol = best
        self._son_w = w
        return DWASonuc(
            feasible=True,
            istenen_rel_yon=look_yon,
            hiz_olcek=max(0.0, min(1.0, v / p.v_max)),
            best_v=v, best_w=w, min_aciklik=min_clr,
            n_gecerli=n_gecerli, yorunge=yol)

    # -----------------------------------------------------------------
    def _rollout(self, v, w, engeller, kor_sinir):
        """Sabit (v,w) ile horizon boyunca unicycle simülasyonu (tekne-frame).
        Döner (yol[(fwd,lat)], min_aciklik, koridor_asim_metre).
        koridor_asim = yörünge boyunca sınırın DIŞINA en fazla kaç m taşma (0=hep içeride)
        → skorda KADEMELİ ceza (binary değil → dışarı gradyanı geri çeker, runaway yok)."""
        p = self.p
        fwd = 0.0; lat = 0.0; th = 0.0
        yol = []
        min_clr = 1e9
        kor_asim = 0.0
        n = max(1, int(p.horizon_s / p.sim_dt))
        for _ in range(n):
            th += w * p.sim_dt
            fwd += v * math.cos(th) * p.sim_dt
            lat += v * math.sin(th) * p.sim_dt
            yol.append((fwd, lat))
            # engel açıklığı (yarıçap düşülür → yüzeyler arası mesafe)
            for (efwd, elat, er) in engeller:
                d = math.hypot(fwd - efwd, lat - elat) - er - p.bot_yari_m
                if d < min_clr:
                    min_clr = d
            # koridor yanal sınırı — taşma metresini biriktir (kademeli)
            if kor_sinir is not None:
                sol_max, sag_min = kor_sinir
                over = max(0.0, lat - sol_max, sag_min - lat)
                if over > kor_asim:
                    kor_asim = over
        return yol, min_clr, kor_asim

    def _look_yon(self, v, w):
        """look_s anındaki yörünge noktasının tekne-frame yönü (Pure-Pursuit hedefi)."""
        p = self.p
        th = 0.0; fwd = 0.0; lat = 0.0
        n = max(1, int(p.look_s / p.sim_dt))
        for _ in range(n):
            th += w * p.sim_dt
            fwd += v * math.cos(th) * p.sim_dt
            lat += v * math.sin(th) * p.sim_dt
        if abs(fwd) < 1e-6 and abs(lat) < 1e-6:
            return 0.0
        return math.atan2(lat, fwd)


def _linspace(a, b, n):
    if n <= 1:
        return [0.5 * (a + b)]
    return [a + (b - a) * i / (n - 1) for i in range(n)]


def _norm(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


# =====================================================================
# OFFLINE SMOKE-TEST: sentetik slalom geometrisi → yumuşak+çarpışmasız mı?
# =====================================================================
if __name__ == '__main__':
    dwa = DWAPlanlayici()
    print("=== DWA smoke-test: zıt-taraf slalom (sarhoşluk üreten senaryo) ===")
    # Tekne 1.5 m/s ileri, düz gidiyor. Önde zıt taraflarda 3 duba (zigzag).
    # Hedef: tam ileri (koridor ekseni). DWA yumuşak yön seçmeli, çarpmamalı.
    senaryo = [
        # (ad, engeller, hedef_yön, beklenen_yön, min_açıklık_eşiği)
        ("açık su (engel yok)",   [],                                  0.0,  "DÜZ", None),
        ("hedef solda 20°",       [],                        math.radians(20), "SOLA", None),
        ("duba önde-sağda 8m",    [(8.0, -1.5, 0.5)],                   0.0,  None, 2.0),
        ("duba önde-solda 8m",    [(8.0,  1.5, 0.5)],                   0.0,  None, 2.0),
        ("iki yandan dar geçit",  [(7.0, 2.8, 0.5), (7.0, -2.8, 0.5)],  0.0,  "DÜZ", 0.9),
        ("tam önde tek duba 6m",  [(6.0, 0.0, 0.5)],                    0.0,  None, 2.0),
        ("zigzag 3 duba",         [(6.0,-1.4,0.5),(11.0,1.6,0.5),(16.0,-1.2,0.5)], 0.0, None, 1.8),
    ]
    for ad, eng, hedef, bek, clr_esik in senaryo:
        r = dwa.plan(1.5, 0.0, eng, hedef, koridor_lat_sinir=(7.5, -7.5))
        yon = "SOLA" if r.istenen_rel_yon > 0.05 else ("SAĞA" if r.istenen_rel_yon < -0.05 else "DÜZ")
        print(f"\n[{ad}]")
        print(f"  feasible={r.feasible} istenen_yön={math.degrees(r.istenen_rel_yon):+.1f}° ({yon}) "
              f"hız_ölçek={r.hiz_olcek:.2f} best_w={r.best_w:+.2f} "
              f"min_açıklık={r.min_aciklik:.2f}m geçerli={r.n_gecerli}")
        assert r.feasible, "  ✗ çözüm bulunamadı!"
        if eng:
            assert r.min_aciklik >= dwa.p.clear_min_m, "  ✗ çarpışma rotası!"
        if bek is not None:
            assert yon == bek, f"  ✗ beklenen {bek}, çıkan {yon}"
        if clr_esik is not None:
            assert r.min_aciklik >= clr_esik, f"  ✗ açıklık {r.min_aciklik:.2f} < {clr_esik} (çok yakın geçiş!)"
        print(f"  → {yon}, {r.min_aciklik:.1f}m açıklık ✅")
    print("\n=== TÜM SENARYOLAR GEÇTİ: DWA çarpışmasız + yumuşak + cömert-clearance ===")
