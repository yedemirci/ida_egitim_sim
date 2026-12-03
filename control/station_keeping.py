"""Station-Keeping (aktif pozisyon-hold) kontrolcüsü — P2 fizibilite-yok kurtarma.

KTR §5.2 / kullanıcı R4 — KÖK NEDEN T4: Parkur 2'de bir sarı engel için
HER İKİ taraftan da geçiş açıklığı yetersizse (planlayıcı ``station_keep=True``
döndürür) tekne GÜÇ KESEREK durmamalı: dalga/rüzgar onu engele veya koridor
duvarına ittirir. Bunun yerine:

  1) REVERSE: kısa, kontrollü geri çekilme (engelden uzaklaş, alan kazan).
  2) HOLD:   geri çekilmiş güvenli pozda AKTİF pozisyon-hold — drift'e karşı
             ileri/geri it (sıfır komut DEĞİL) + heading'i sabit tut. Bu sırada
             çağıran taraf taze ``plan_path`` çıktısını geçirir; fizibilite
             dönünce (``station_keep==False``) ``done=True`` → uygun taraftan
             devam edilir.

GÜÇ KESME YOK — her iki fazda da AKTİF motor kuvveti uygulanır.

İŞARET/BİRİM KONVANSİYONU (tüm P2 modülleriyle AYNI):
  - pozitif speed = İLERİ, negatif = GERİ.
  - turn + = SOLA (CCW).
  - motor_cmd = (left, right) = (speed - turn, speed + turn)  [send_speed ile aynı].
  - heading rad, ENU 0=Doğu, +pi/2=Kuzey; lateral + = sol/port.
  - ±1200 clip çağıran tarafın send_speed'inde ZATEN var (burada uygulanmaz).

PURE Python: yalnız math + common.geodetic + dataclass. ROS/cv2/numpy YOK →
state-siz matematik gibi smoke-test edilebilir (zaman ``now`` dışarıdan verilir).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

if __package__ in (None, ""):  # 'python3 control/station_keeping.py' ile dogrudan calistirma
    import os
    import sys
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from common.geodetic import gps_bearing, gps_distance, normalize_angle


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


@dataclass
class StationKeepingParam:
    """Station-keeping ayar parametreleri (sahada YAML'a çekilebilir)."""
    reverse_sure: float = 1.8        # s — kontrollü geri çekilme süresi
    reverse_pwm: float = -320.0      # geri çekilme motor komutu (negatif = geri)
    hold_kp_pos: float = 40.0        # PWM / m — ileri/geri drift karşı kuvvet kazancı
    hold_kp_head: float = 120.0      # PWM / rad — heading-hold turn kazancı
    hold_max_pwm: float = 200.0      # hold fazı motor doygunluk siniri (PWM)
    fizibilite_periyot: float = 0.5  # s — plan_yeniden fizibilite kontrol periyodu
    max_sure: float = 12.0           # s — fail-safe: aşılırsa STATE_REVERSE/Tier2 devir


# Faz sabitleri (string yerine ucuz int karşılaştırma; loglarda okunur isim için map)
FAZ_REVERSE = 'REVERSE'
FAZ_HOLD = 'HOLD'


class StationKeepingKontrol:
    """Aktif pozisyon-hold + kontrollü geri çekilme durum makinesi (PURE).

    Kullanım (çağıran p2_kontrol):
        if self._p2_station_aktif:
            sk = self.station_keeping.degerlendir(now, lat, lon, heading,
                                                  plan_yeniden=plan)
            if sk['done']:
                self._p2_station_aktif = False
                self.station_keeping.sifirla()
                # ... normal akışa düş (devam)
            else:
                left, right = sk['motor_cmd']
                self.send_speed(left, right)
                return
        elif plan.get('station_keep'):
            self._p2_station_aktif = True
            self.station_keeping.baslat(now, lat, lon, heading)
            sk = self.station_keeping.degerlendir(now, lat, lon, heading,
                                                  plan_yeniden=plan)
            left, right = sk['motor_cmd']
            self.send_speed(left, right)
            return
    """

    def __init__(self, reverse_sure: float = 1.8, reverse_pwm: float = -320.0,
                 hold_kp_pos: float = 40.0, hold_kp_head: float = 120.0,
                 hold_max_pwm: float = 200.0, fizibilite_periyot: float = 0.5,
                 max_sure: float = 12.0):
        self.param = StationKeepingParam(
            reverse_sure=reverse_sure, reverse_pwm=reverse_pwm,
            hold_kp_pos=hold_kp_pos, hold_kp_head=hold_kp_head,
            hold_max_pwm=hold_max_pwm, fizibilite_periyot=fizibilite_periyot,
            max_sure=max_sure)
        self.sifirla()

    # ------------------------------------------------------------------
    def sifirla(self) -> None:
        """Tüm faz/snapshot state'ini temizle (manevra bittiğinde çağrılır)."""
        self.faz = None
        self.baslangic_t = None        # TÜM manevranın başlangıcı (max_sure için)
        self.faz_baslangic_t = None    # AKTİF fazın başlangıcı (REVERSE süresi için)
        self.hold_lat = None
        self.hold_lon = None
        self.hold_heading = None
        self.son_fizibilite_t = None

    def aktif(self) -> bool:
        return self.faz is not None

    # ------------------------------------------------------------------
    def baslat(self, now: float, bot_lat: float, bot_lon: float,
               heading: float) -> None:
        """Manevrayı başlat: REVERSE fazına gir.

        HOLD snapshot'ı (geri çekilmiş güvenli poz) REVERSE bitince ALINIR —
        burada DEĞİL — çünkü güvenli poz geri çekildikten SONRAKİ konumdur.
        """
        self.faz = FAZ_REVERSE
        self.baslangic_t = now
        self.faz_baslangic_t = now
        self.hold_lat = None
        self.hold_lon = None
        self.hold_heading = None
        self.son_fizibilite_t = now

    # ------------------------------------------------------------------
    def degerlendir(self, now: float, bot_lat: float, bot_lon: float,
                    heading: float, plan_yeniden) -> dict:
        """Bir tik: faz mantığını yürüt, motor komutu üret.

        Args:
            now         : monotonik saat (s) — dışarıdan (time.time()).
            bot_lat/lon : güncel GPS.
            heading     : güncel yaw (rad, ENU).
            plan_yeniden: çağıranın geçirdiği TAZE plan_path çıktısı (dict) veya
                          None. ``plan_yeniden['station_keep']==False`` → kaçınma
                          yeniden fizibil → done=True.

        Returns:
            dict: {'turn', 'speed', 'motor_cmd':(left,right), 'faz', 'done', 'reason'}
            GÜÇ KESME YOK — her fazda aktif kuvvet.
        """
        if self.faz is None:
            # Çağrı sırası hatası — güvenli tarafta: done bildir, hareket yok.
            return self._cikti(0.0, 0.0, 'NONE', True, 'baslat_cagrilmadi')

        # --- Fail-safe: toplam manevra süresi aşıldı → üst katmana devret ---
        if self.baslangic_t is not None and (now - self.baslangic_t) > self.param.max_sure:
            return self._cikti(0.0, 0.0, self.faz, True, 'timeout_reverse_devret')

        # --- FİZİBİLİTE: belirli periyotla taze planı kontrol et ---
        # Fizibilite dönerse (iki-taraf-infeasible engel kalktı) → devam.
        if self.son_fizibilite_t is None:
            self.son_fizibilite_t = now
        if (now - self.son_fizibilite_t) >= self.param.fizibilite_periyot:
            self.son_fizibilite_t = now
            if plan_yeniden is not None and not plan_yeniden.get('station_keep', False):
                return self._cikti(0.0, 0.0, self.faz, True, 'fizibil_devam')

        # --- REVERSE fazı: kontrollü geri çekilme (turn=0, düz geri) ---
        if self.faz == FAZ_REVERSE:
            if (now - self.faz_baslangic_t) < self.param.reverse_sure:
                rev = self.param.reverse_pwm
                # motor_cmd = (speed - turn, speed + turn), turn=0 → (rev, rev)
                return self._cikti(0.0, rev, FAZ_REVERSE, False, 'reverse')
            # REVERSE bitti → HOLD'a geç, geri çekilmiş güvenli pozu snapshot al
            self.faz = FAZ_HOLD
            self.faz_baslangic_t = now
            self.hold_lat = bot_lat
            self.hold_lon = bot_lon
            self.hold_heading = heading
            # Aynı tikte HOLD mantığına düş (komut boşa gitmesin)

        # --- HOLD fazı: aktif pozisyon-hold (Pure-Pursuit-to-self) ---
        # Drift'e karşı it: hold noktasına olan İLERİ projeksiyonlu mesafe ×kp.
        # speed SIFIR DEĞİL — dalga/rüzgar tekneyi ittikçe karşı kuvvet uygulanır.
        d = gps_distance(bot_lat, bot_lon, self.hold_lat, self.hold_lon)
        brg = gps_bearing(bot_lat, bot_lon, self.hold_lat, self.hold_lon)
        pos_err_fwd = d * math.cos(normalize_angle(brg - heading))  # +ileri/-geri drift
        speed = _clamp(self.param.hold_kp_pos * pos_err_fwd,
                       -self.param.hold_max_pwm, self.param.hold_max_pwm)

        head_err = normalize_angle(self.hold_heading - heading)
        turn = _clamp(self.param.hold_kp_head * head_err,
                      -self.param.hold_max_pwm, self.param.hold_max_pwm)

        return self._cikti(turn, speed, FAZ_HOLD, False, 'hold')

    # ------------------------------------------------------------------
    def _cikti(self, turn: float, speed: float, faz, done: bool,
               reason: str) -> dict:
        """Standart çıktı sözlüğü (motor_cmd send_speed konvansiyonunda)."""
        left = speed - turn
        right = speed + turn
        return {
            'turn': turn,
            'speed': speed,
            'motor_cmd': (left, right),
            'faz': faz,
            'done': done,
            'reason': reason,
        }


# ============================================================================
# SMOKE TEST  (python3 control/station_keeping.py)
# ============================================================================
if __name__ == "__main__":
    import math as _m

    LAT0, LON0 = -33.724223, 150.679736
    COSL = _m.cos(_m.radians(LAT0))
    HEAD = _m.pi / 2.0  # kuzeye bakiyor

    def enu_to_gps(east, north, lat0=LAT0, lon0=LON0):
        return (lat0 + north / 111000.0, lon0 + east / (111000.0 * COSL))

    sk = StationKeepingKontrol()
    INF = {'station_keep': True}     # iki taraf infeasible (kaçınma yok)
    OK = {'station_keep': False}     # fizibilite döndü

    print("=== Station-keeping smoke test ===")
    t = 100.0
    sk.baslat(t, LAT0, LON0, HEAD)
    assert sk.aktif(), "baslat sonrasi aktif olmali"

    # --- 1) REVERSE fazi: ~1.8s boyunca motor NEGATIF (geri), turn=0 ---
    print("--- REVERSE fazi (motor negatif beklenir) ---")
    rev_neg = True
    for k in range(4):  # 0.0, 0.4, 0.8, 1.2 s
        tt = t + 0.4 * k
        r = sk.degerlendir(tt, LAT0, LON0, HEAD, plan_yeniden=INF)
        l, rr = r['motor_cmd']
        print(f"  t+{0.4*k:.1f}s faz={r['faz']} speed={r['speed']:+.0f} "
              f"turn={r['turn']:+.0f} L/R={l:+.0f}/{rr:+.0f} done={r['done']}")
        assert r['faz'] == FAZ_REVERSE and r['done'] is False
        assert r['speed'] < 0 and l < 0 and rr < 0
        rev_neg = rev_neg and (l < 0 and rr < 0)
    assert rev_neg, "REVERSE fazinda motor negatif olmali"

    # --- 2) HOLD'a gec: reverse_sure (1.8s) sonrasi snapshot alinir ---
    # Tekneyi hold noktasi olacak yerde tut (drift yok) → ilk HOLD ~0 speed.
    t_hold = t + 2.0
    r = sk.degerlendir(t_hold, LAT0, LON0, HEAD, plan_yeniden=INF)
    print(f"--- HOLD'a gecis: faz={r['faz']} speed={r['speed']:+.0f} ---")
    assert r['faz'] == FAZ_HOLD, "1.8s sonra HOLD beklenir"

    # --- 3) HOLD: yapay drift — hold'dan 2m İLERİ (kuzey) it → speed NEGATIF (geri çek) ---
    # heading kuzey → ileri = +north. Tekne hold'un 2m ilerisinde → geri itmeli.
    drift_lat, drift_lon = enu_to_gps(0.0, 2.0)  # hold'dan 2m kuzey (ileri)
    # son_fizibilite_t'yi ASMAMAK için INF geçiyoruz ve periyot içinde kalıyoruz
    r = sk.degerlendir(t_hold + 0.1, drift_lat, drift_lon, HEAD, plan_yeniden=INF)
    l, rr = r['motor_cmd']
    print(f"--- HOLD drift +2m ileri: speed={r['speed']:+.0f} "
          f"L/R={l:+.0f}/{rr:+.0f} done={r['done']} ---")
    assert r['speed'] < 0, "ileri drift'te speed NEGATIF (geri çekme) olmali, sifir DEGIL"
    assert r['done'] is False

    # --- 4) HOLD: geri drift (2m geri) → speed POZITIF (ileri it) ---
    drift_lat2, drift_lon2 = enu_to_gps(0.0, -2.0)  # hold'dan 2m geri
    r = sk.degerlendir(t_hold + 0.2, drift_lat2, drift_lon2, HEAD, plan_yeniden=INF)
    print(f"--- HOLD drift -2m geri: speed={r['speed']:+.0f} ---")
    assert r['speed'] > 0, "geri drift'te speed POZITIF (ileri it) olmali"

    # --- 5) HOLD: heading sapmasi → turn karsi yonde (heading-hold) ---
    # Tekne 10° sağa (saat yönü) sapmış → CCW (+turn, sola) düzeltme beklenir.
    r = sk.degerlendir(t_hold + 0.3, LAT0, LON0, HEAD - _m.radians(10),
                       plan_yeniden=INF)
    print(f"--- HOLD heading -10°: turn={r['turn']:+.0f} (pozitif=CCW/sola) ---")
    assert r['turn'] > 0, "saga sapmada turn pozitif (sola düzeltme) olmali"

    # --- 6) FIZIBILITE döndü: plan_yeniden.station_keep=False → done=True ---
    # fizibilite_periyot (0.5s) geçtikten sonra kontrol edilir.
    r = sk.degerlendir(t_hold + 1.0, LAT0, LON0, HEAD, plan_yeniden=OK)
    print(f"--- FIZIBIL döndü: done={r['done']} reason={r['reason']} ---")
    assert r['done'] is True and r['reason'] == 'fizibil_devam'

    # --- 7) max_sure fail-safe: timeout → done + devret reason ---
    sk2 = StationKeepingKontrol(max_sure=2.0)
    sk2.baslat(0.0, LAT0, LON0, HEAD)
    r = sk2.degerlendir(5.0, LAT0, LON0, HEAD, plan_yeniden=INF)
    print(f"--- max_sure timeout: done={r['done']} reason={r['reason']} ---")
    assert r['done'] is True and r['reason'] == 'timeout_reverse_devret'

    print("STATION-KEEPING SMOKE TEST OK")
