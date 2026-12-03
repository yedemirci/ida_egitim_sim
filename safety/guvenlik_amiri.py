"""L6 Guvenlik Amiri — Parkur 2 katmanli savunma sistemi (safety/, KTR §5).

4-tier katmanli savunma + histerezisli gecisler + rate-limiting:

    Tier 0 (PRIMARY)  : L3 planlanan iz Pure Pursuit ile takip edilir. Normal.
    Tier 1 (REAKTIF)  : Engel R1=5.0m icinde + carpisma bearing'inde -> VFH-vari
                        reaktif yanal dürtme (engelin zit yonune turn) + yavasla.
                        Gec tespitleri yakalar.
    Tier 2 (REVERSE)  : Engel R2=2.5m icinde + yaklasiyor -> KONTROLLU yumusak
                        cok-fazli geri manevra (mevcut STATE_REVERSE makinesi),
                        sonra L3 yeniden planla + etrafindan dolas.
    Tier 3 (LOST)     : Koridor t1=5s+ kayip -> 3 kademe kurtarma:
                          kademe 1 (5-8s)  : yavasla + GN5 heading tut
                          kademe 2 (8-30s) : yerinde tarama (STATE_ROTATE)
                          kademe 3 (30s+)  : fail-safe dur (STATE_FINISH)

Tasarim hedefi (kullanicinin sert gereksinimleri):
  1. HER HAREKET YUMUSAK  -> histerezis (±0.5m / ±1.0m) + rate-limit, thrashing yok.
  2. ASLA koridor disi    -> L3 duvar clamp birincil; bu modul reaktif emniyet seridi.
  3. Sari engeller UZAKTAN -> L3 18m horizon (birincil); Tier 1/2 yalnizca fallback.
  4. KONTROLLU REVERSE     -> Tier 2, mevcut STATE_REVERSE makinesini yumusak
                             parametrelerle KULLANIR (kaldirilmaz, fallback olarak gelir).
  5. Koridor kaybi         -> Tier 3 kademeli kurtarma.
  6. DOGRU TTC             -> hiz carpani L5'ten gelir (path-relative); burada
                             yalnizca tier hiz_carpani uygulanir.

ENTEGRASYON: gorev1_otonom.py p2_kontrol(...) icinde, L3 plani + L4 Pure Pursuit
turn/speed komutlarini bu amire SUNAR; amir tier'a gore turn/speed'i moduler eder
ve gerektiginde state_request ile mevcut durum makinesini tetikler. P1 yolu DEGISMEZ.

PURE Python: yalniz math/dataclass/typing + common.geodetic. ROS/cv2/numpy YOK.
Isaret/birim konvansiyonu (tum P2 modulleri AYNI):
  - ENU acilari rad, 0=Dogu, +pi/2=Kuzey. normalize_angle ile [-pi, pi].
  - lateral isareti: + = SOL/port, - = SAG/starboard.
  - turn isareti   : + = sola / CCW  (send_speed: left=speed-turn, right=speed+turn).
"""
import math
from typing import TYPE_CHECKING, Dict, List, Optional, Tuple

# Import-safe: hem `python3 -m safety.guvenlik_amiri` hem de
# `python3 safety/guvenlik_amiri.py` (repo kökü sys.path'te değilken) çalışsın
# diye savunmalı import (koridor_modeli.py / yerel_planlayici.py ile aynı desen).
try:
    from common.geodetic import gps_bearing, gps_distance, normalize_angle
except ImportError:  # pragma: no cover - sadece standalone çalıştırmada
    import os
    import sys
    _KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    if _KOK not in sys.path:
        sys.path.insert(0, _KOK)
    from common.geodetic import gps_bearing, gps_distance, normalize_angle

if TYPE_CHECKING:  # yalniz tip ipucu — runtime'da import edilmez (PURE kalir)
    from mission.obstacle_map import Buoy


# ---------------------------------------------------------------------------
# Yardimci: oran sinirlayici (rate limiter) — yumusak giris/cikis garantisi
# ---------------------------------------------------------------------------
class OranSinirlayici:
    """Bir degerin saniyedeki maksimum degisimini sinirlar (PWM/s, birim/s).

    Ani sicrama (sert donus / hiz zipi) olmamasini saglar. `simdi` disaridan
    verilir -> deterministik, testlenebilir.
    """

    def __init__(self, oran: float):
        self.oran = float(oran)         # birim / saniye
        self.son_deger = 0.0
        self.son_zaman: Optional[float] = None

    def sinirla(self, hedef: float, simdi: float) -> float:
        if self.son_zaman is None:
            # Ilk tik: hedefe otur (baslangic rampasi artefakti olmasin).
            self.son_zaman = simdi
            self.son_deger = float(hedef)
            return self.son_deger
        dt = simdi - self.son_zaman
        if dt < 1e-3:
            dt = 1e-3
        self.son_zaman = simdi
        dmax = self.oran * dt
        delta = float(hedef) - self.son_deger
        if delta > dmax:
            delta = dmax
        elif delta < -dmax:
            delta = -dmax
        self.son_deger += delta
        return self.son_deger

    def sifirla(self, deger: float = 0.0):
        self.son_deger = float(deger)
        self.son_zaman = None


# ---------------------------------------------------------------------------
# L6 Guvenlik Amiri
# ---------------------------------------------------------------------------
class GuvenlikAmiri:
    """4-tier katmanli savunma durum makinesi (histerezis + rate-limit)."""

    # --- Tier kimlikleri ---
    TIER_PRIMARY = 0     # L3 plan normal takip
    TIER_REACTIVE = 1    # VFH-vari reaktif dürtme
    TIER_REVERSE = 2     # kontrollu geri manevra
    TIER_LOST = 3        # koridor kaybi kurtarma

    # --- Carpisma konisi: bu yarim aci icindeki engel "onumuzde / tehdit" ---
    CARPISMA_KONI_RAD = 1.31  # ~75°

    # --- Tier 1 reaktif parametreleri ---
    TIER1_KACIS_GENLIK = 200.0   # PWM tepe reaktif yanal dürtme
    TIER1_HIZ_CARPANI = 0.6      # base hiz çarpani (API kontrat: speed*0.6)

    # --- Tier 2 kontrollu reverse 4-faz (geri / dur / dön / ileri) ---
    TIER2_FAZ_SURELERI = (2.5, 1.0, 1.2, 1.5)   # toplam 6.2s yumusak manevra
    TIER2_GERI_PWM = 350.0
    TIER2_DONUS_PWM = 200.0      # faz 3 yerinde donus tepe PWM (~30°)
    TIER2_ILERI_PWM = 400.0

    # --- Tier 3 koridor kaybi kademe hiz çarpanlari ---
    TIER3_K1_HIZ_CARPANI = 0.4   # yavasla + heading tut

    def __init__(self,
                 R1_giris: float = 5.0, R1_cikis: float = 5.5,
                 R2_giris: float = 2.5, R2_cikis: float = 3.5,
                 koridor_t1: float = 5.0, koridor_t2: float = 8.0,
                 koridor_t3: float = 30.0,
                 rate_limit_turn: float = 120.0,
                 R2_giris_gecikme: float = 0.5,
                 rate_limit_speed: float = 200.0,
                 # Mevcut node durum sabitleri (gorev1_otonom.py ile birebir)
                 STATE_NAVIGATE: int = 1, STATE_ROTATE: int = 4,
                 STATE_REVERSE: int = 5, STATE_FINISH: int = 3):
        # Histerezis esikleri (giris < cikis -> thrashing yok)
        self.R1_giris = R1_giris
        self.R1_cikis = R1_cikis
        self.R2_giris = R2_giris
        self.R2_cikis = R2_cikis
        self.R2_giris_gecikme = R2_giris_gecikme
        # Koridor kaybi zaman esikleri
        self.koridor_t1 = koridor_t1
        self.koridor_t2 = koridor_t2
        self.koridor_t3 = koridor_t3
        # Durum sabitleri
        self.STATE_NAVIGATE = STATE_NAVIGATE
        self.STATE_ROTATE = STATE_ROTATE
        self.STATE_REVERSE = STATE_REVERSE
        self.STATE_FINISH = STATE_FINISH

        # --- Durum makinesi degiskenleri ---
        self.tier = self.TIER_PRIMARY
        self._tier_giris_zamani = 0.0
        # Tier 2 (reverse) faz takibi
        self._reverse_baslangic: Optional[float] = None
        self._reverse_faz: Optional[int] = None
        self._reverse_yon = 1.0          # +1 sola, -1 saga (acik serit)
        # Tier 2 giris gecikmesi (false-positive bastirma)
        self._r2_aday_zaman: Optional[float] = None

        # --- Rate-limiter'lar (yumusakhk garantisi) ---
        self._kacis_limiter = OranSinirlayici(rate_limit_turn)   # reaktif turn add
        self._hiz_limiter = OranSinirlayici(rate_limit_speed)    # son hiz degeri

        # Son sonuc (debug / log)
        self._son_sonuc: Dict = {}

    # ------------------------------------------------------------------
    # ANA API
    # ------------------------------------------------------------------
    def degerlendir(self,
                    plan: Optional[dict],
                    turn_cmd: float,
                    speed_cmd: float,
                    engeller: "List[Buoy]",
                    bot_lat: float, bot_lon: float, bot_heading: float,
                    koridor_gorunur: bool,
                    vision_last_seen_s: float,
                    now: float,
                    wall_bilgi=None) -> Dict:
        """Tier'lari degerlendir, turn/speed komutlarini emniyet acisindan modüle et.

        Args:
            plan: L3 YerelPlanlayici.plan_path ciktisi (dict) veya None. Anahtarlar:
                  'valid'(bool), 'lane_sign'(+1 sol/-1 sag), 'engel_yok'(bool)...
            turn_cmd:  L4 Pure Pursuit + PID'den gelen nominal turn power.
            speed_cmd: L5 HizPolitikasi'ndan gelen nominal hiz (PWM).
            engeller:  BuoyMap.get_obstacles() -> onayli SARI dubalar.
            bot_lat/lon/heading: tekne ENU pozu (heading rad, 0=Dogu).
            koridor_gorunur: koridor (turuncu duvar) bu an gorunuyor mu.
            vision_last_seen_s: koridorun en son gorulmesinden bu yana gecen saniye
                                (gorunuyorsa 0 kabul edilir).
            now: monotonik zaman (s).

        Doner: {
            'tier': 0|1|2|3,
            'turn': float,           # emniyet-modüle turn power
            'speed': float,          # emniyet-modüle hiz (PWM)
            'reverse_active': bool,  # Tier 2 kontrollu geri manevra aktif mi
            'state_request': int|None,  # mevcut durum makinesi icin istek (level)
            'reason': str,
            # ekstra (opsiyonel okuyucular icin):
            'kademe': int|None, 'faz': int|None, 'motor_cmd': tuple|None,
            'kacis_yonu': float, 'en_yakin_m': float, 'durum': dict,
        }
        """
        plan = plan or {}
        # Koridor gorunuyorsa kayip suresi 0; degilse disaridan verilen sure.
        kayip_sure = 0.0 if koridor_gorunur else max(0.0, float(vision_last_seen_s))

        # 1) Metrik: onumuzdeki en yakin engel + kacis yonu
        en_yakin_m, kacis_yonu, onde = self._en_yakin_engel(
            engeller, bot_lat, bot_lon, bot_heading)

        # 2) Tier gecisleri (histerezis + entry delay)
        self._tier_gecisleri(en_yakin_m, onde, kacis_yonu, plan,
                             koridor_gorunur, kayip_sure, now)

        # 3) Tier aksiyonu
        if self.tier == self.TIER_PRIMARY:
            sonuc = self._tier0_primary(turn_cmd, speed_cmd, now)
        elif self.tier == self.TIER_REACTIVE:
            sonuc = self._tier1_reaktif(turn_cmd, speed_cmd,
                                        en_yakin_m, kacis_yonu, now,
                                        wall_bilgi=wall_bilgi)
        elif self.tier == self.TIER_REVERSE:
            sonuc = self._tier2_reverse(speed_cmd, now)
        else:  # TIER_LOST
            sonuc = self._tier3_lost(turn_cmd, speed_cmd, kayip_sure, now)

        # Ortak alanlar
        sonuc.setdefault('reverse_active', self.tier == self.TIER_REVERSE)
        sonuc.setdefault('state_request', None)
        sonuc.setdefault('kademe', None)
        sonuc.setdefault('faz', None)
        sonuc.setdefault('motor_cmd', None)
        sonuc['kacis_yonu'] = kacis_yonu
        sonuc['en_yakin_m'] = en_yakin_m
        sonuc['durum'] = {
            'tier': self.tier,
            'reverse_faz': self._reverse_faz,
            'kayip_sure': round(kayip_sure, 2),
            'onde_engel': onde,
        }
        self._son_sonuc = sonuc
        return sonuc

    # ------------------------------------------------------------------
    # TIER GECISLERI
    # ------------------------------------------------------------------
    def _tier_gecisleri(self, en_yakin_m, onde, kacis_yonu, plan,
                       koridor_gorunur, kayip_sure, now):
        # --- Tier 2 KILITLI: kontrollu manevra yarida kesilmez ---
        if self.tier == self.TIER_REVERSE:
            elapsed = now - (self._reverse_baslangic or now)
            if elapsed >= sum(self.TIER2_FAZ_SURELERI):
                # Manevra tamamlandi -> Primary'e dön, L3 yeniden planlasin.
                self._primary_ye_don(now)
            return

        # --- En yuksek aciliyet: cok yakin engel -> kontrollu REVERSE ---
        if en_yakin_m < self.R2_giris and onde:
            if self._r2_aday_zaman is None:
                self._r2_aday_zaman = now
            if (now - self._r2_aday_zaman) >= self.R2_giris_gecikme:
                # 0.5s teyit -> manevrayi baslat
                self.tier = self.TIER_REVERSE
                self._tier_giris_zamani = now
                self._reverse_baslangic = now
                self._reverse_faz = 1
                # Acik serit: L3 lane_sign varsa onu, yoksa engelin zit yonu
                lane = plan.get('lane_sign')
                self._reverse_yon = float(lane) if lane else kacis_yonu
                self._r2_aday_zaman = None
            else:
                # Teyit bekleniyor -> bu arada reaktif kac (cok yakin engel)
                self.tier = self.TIER_REACTIVE
                self._tier_giris_zamani = now
            return
        else:
            self._r2_aday_zaman = None

        # --- Koridor kaybi -> Tier 3 (REVERSE'den sonra ikinci oncelik) ---
        if self.tier == self.TIER_LOST:
            if koridor_gorunur or kayip_sure <= self.koridor_t1:
                # Koridor geri geldi -> normale dön.
                self._primary_ye_don(now)
            return
        if kayip_sure > self.koridor_t1:
            self.tier = self.TIER_LOST
            self._tier_giris_zamani = now
            return

        # --- R1 histerezisi: Primary <-> Reaktif ---
        if self.tier == self.TIER_REACTIVE:
            if (en_yakin_m > self.R1_cikis) or (not onde):
                self.tier = self.TIER_PRIMARY
                self._tier_giris_zamani = now
        else:  # PRIMARY
            if en_yakin_m < self.R1_giris and onde:
                self.tier = self.TIER_REACTIVE
                self._tier_giris_zamani = now

    def _primary_ye_don(self, now):
        self.tier = self.TIER_PRIMARY
        self._tier_giris_zamani = now
        self._reverse_baslangic = None
        self._reverse_faz = None
        self._r2_aday_zaman = None

    # ------------------------------------------------------------------
    # TIER AKSIYONLARI
    # ------------------------------------------------------------------
    def _tier0_primary(self, turn_cmd, speed_cmd, now) -> Dict:
        """L3 plani degismeden gecer; reaktif dürtme 0'a yumusakca söner."""
        kacis = self._kacis_limiter.sinirla(0.0, now)
        turn = turn_cmd + kacis
        speed = self._hiz_limiter.sinirla(speed_cmd, now)
        return {
            'tier': 0,
            'turn': turn,
            'speed': speed,
            'reverse_active': False,
            'state_request': None,
            'reason': 'Tier0 normal: L3 plan takibi',
        }

    def _tier1_reaktif(self, turn_cmd, speed_cmd, en_yakin_m, kacis_yonu, now,
                       wall_bilgi=None) -> Dict:
        """VFH-vari: engelin zit yonune yanal dürtme + yavasla.

        wall_bilgi (opsiyonel, F5): (wall_clearance_m, duvar_yonu) — duvar_yonu
        +1 = yakin duvar SOLDA, -1 = SAGDA. Kacis yonu tekneyi <2.5m'lik duvara
        DOGRU itiyorsa genlik yariya kisilir (duvar-koru; None -> eski davranis).
        """
        # Yakinlik [0,1]: R1 sinirinda zayif, cok yakinda guclu
        yakinlik = (self.R1_giris - en_yakin_m) / max(self.R1_giris, 1e-6)
        if yakinlik < 0.0:
            yakinlik = 0.0
        elif yakinlik > 1.0:
            yakinlik = 1.0
        hedef_kacis = self.TIER1_KACIS_GENLIK * (0.4 + 0.6 * yakinlik) * kacis_yonu
        if (wall_bilgi is not None and wall_bilgi[0] is not None
                and wall_bilgi[0] < 2.5
                and (kacis_yonu > 0) == (wall_bilgi[1] > 0)):
            hedef_kacis *= 0.5   # F5: kacis dar duvara dogru -> genligi kis
        kacis = self._kacis_limiter.sinirla(hedef_kacis, now)
        turn = turn_cmd + kacis
        speed = self._hiz_limiter.sinirla(speed_cmd * self.TIER1_HIZ_CARPANI, now)
        yon_txt = 'sol' if kacis_yonu > 0 else 'sag'
        return {
            'tier': 1,
            'turn': turn,
            'speed': speed,
            'reverse_active': False,
            'state_request': None,
            'reason': f'Tier1 reaktif: engel {en_yakin_m:.1f}m, {yon_txt}a kacis',
        }

    def _tier2_reverse(self, speed_cmd, now) -> Dict:
        """4-fazli kontrollu geri manevra (mevcut STATE_REVERSE makinesi).

        Amir motorlari dogrudan surmez; mevcut STATE_REVERSE durum makinesini
        tetikler (state_request) ve yumusak referans motor_cmd uretir (dogrudan
        suren cagiranlar icin). turn/speed = 0 (durum makinesi sahiplenir).
        """
        elapsed = now - (self._reverse_baslangic or now)
        t1, t2, t3, t4 = self.TIER2_FAZ_SURELERI
        yon = self._reverse_yon
        if elapsed < t1:
            faz = 1
            motor = (-self.TIER2_GERI_PWM, -self.TIER2_GERI_PWM)
            faz_txt = 'geri'
        elif elapsed < t1 + t2:
            faz = 2
            motor = (0.0, 0.0)
            faz_txt = 'dur'
        elif elapsed < t1 + t2 + t3:
            faz = 3
            # Yerinde donus: turn=+ (sola) -> left=-, right=+
            motor = (-self.TIER2_DONUS_PWM * yon, self.TIER2_DONUS_PWM * yon)
            faz_txt = 'donus'
        else:
            faz = 4
            motor = (self.TIER2_ILERI_PWM, self.TIER2_ILERI_PWM)
            faz_txt = 'ileri'
        self._reverse_faz = faz
        # Reaktif/hiz limiterlerini 0'a cek (manevra sonrasi yumusak resume).
        self._kacis_limiter.sinirla(0.0, now)
        self._hiz_limiter.sinirla(0.0, now)
        yon_txt = 'sol' if yon > 0 else 'sag'
        return {
            'tier': 2,
            'turn': 0.0,
            'speed': 0.0,
            'reverse_active': True,
            'state_request': self.STATE_REVERSE,
            'reason': f'Tier2 kontrollu reverse faz{faz}({faz_txt}), kurtarma {yon_txt}',
            'faz': faz,
            'motor_cmd': motor,
        }

    def _tier3_lost(self, turn_cmd, speed_cmd, kayip_sure, now) -> Dict:
        """Koridor kaybi 3-kademe kurtarma."""
        if kayip_sure < self.koridor_t2:
            # Kademe 1 (t1-t2): yavasla + mevcut heading'i tut (GPS fallback turn).
            kacis = self._kacis_limiter.sinirla(0.0, now)
            turn = turn_cmd + kacis
            speed = self._hiz_limiter.sinirla(
                speed_cmd * self.TIER3_K1_HIZ_CARPANI, now)
            return {
                'tier': 3, 'kademe': 1,
                'turn': turn, 'speed': speed,
                'reverse_active': False,
                'state_request': None,
                'reason': f'Tier3-k1 koridor kayip {kayip_sure:.0f}s: yavasla+heading tut',
            }
        elif kayip_sure < self.koridor_t3:
            # Kademe 2 (t2-t3): yerinde tarama (durum makinesi sahiplenir).
            self._kacis_limiter.sinirla(0.0, now)
            speed = self._hiz_limiter.sinirla(0.0, now)
            return {
                'tier': 3, 'kademe': 2,
                'turn': 0.0, 'speed': speed,
                'reverse_active': False,
                'state_request': self.STATE_ROTATE,
                'reason': f'Tier3-k2 koridor kayip {kayip_sure:.0f}s: yerinde tarama',
            }
        else:
            # Kademe 3 (t3+): fail-safe dur.
            self._kacis_limiter.sinirla(0.0, now)
            speed = self._hiz_limiter.sinirla(0.0, now)
            return {
                'tier': 3, 'kademe': 3,
                'turn': 0.0, 'speed': 0.0,
                'reverse_active': False,
                'state_request': self.STATE_FINISH,
                'reason': f'Tier3-k3 koridor kayip {kayip_sure:.0f}s: FAIL-SAFE DUR',
            }

    # ------------------------------------------------------------------
    # YARDIMCI: onumuzdeki en yakin engel + kacis yonu
    # ------------------------------------------------------------------
    def _en_yakin_engel(self, engeller, bot_lat, bot_lon, bot_heading
                        ) -> Tuple[float, float, bool]:
        """Carpisma konisi (±~75°) icindeki en yakin engeli bul.

        Doner: (en_yakin_m, kacis_yonu, onde)
          en_yakin_m : metre (engel yoksa +inf)
          kacis_yonu : +1=sola dön (engel sagda), -1=saga dön (engel solda)
                       (turn isaret konvansiyonu: + = sola/CCW)
          onde       : konide en az bir engel var mi
        """
        en_yakin = float('inf')
        en_yakin_rb = 0.0
        onde = False
        if not engeller:
            return en_yakin, 1.0, onde
        for e in engeller:
            try:
                d = gps_distance(bot_lat, bot_lon, e.lat, e.lon)
                brg = gps_bearing(bot_lat, bot_lon, e.lat, e.lon)
            except AttributeError:
                continue
            rb = normalize_angle(brg - bot_heading)  # + = sol
            if abs(rb) >= self.CARPISMA_KONI_RAD:
                continue  # yan/arka -> carpisma tehdidi degil
            if d < en_yakin:
                en_yakin = d
                en_yakin_rb = rb
                onde = True
        # Kacis: engel solda (rb>0) ise saga dön (turn<0); engel sagda ise sola (turn>0)
        if en_yakin_rb > 1e-3:
            kacis_yonu = -1.0
        elif en_yakin_rb < -1e-3:
            kacis_yonu = 1.0
        else:
            kacis_yonu = 1.0  # tam önde -> varsayilan sola
        return en_yakin, kacis_yonu, onde

    # ------------------------------------------------------------------
    def sifirla(self):
        """Durumu sifirla (P2'den cikista veya yeniden baslatmada)."""
        self.tier = self.TIER_PRIMARY
        self._tier_giris_zamani = 0.0
        self._reverse_baslangic = None
        self._reverse_faz = None
        self._reverse_yon = 1.0
        self._r2_aday_zaman = None
        self._kacis_limiter.sifirla(0.0)
        self._hiz_limiter.sifirla(0.0)
        self._son_sonuc = {}

    def get_stats(self) -> Dict:
        return {
            'tier': self.tier,
            'reverse_faz': self._reverse_faz,
            'reverse_yon': self._reverse_yon,
            'son_reason': self._son_sonuc.get('reason', ''),
        }


# ===========================================================================
# SMOKE TEST — python3 safety/guvenlik_amiri.py
# ===========================================================================
if __name__ == '__main__':
    import sys
    import os
    from dataclasses import dataclass

    # common.geodetic import edilebilsin diye proje kokunu path'e ekle.
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

    @dataclass
    class SahteDuba:
        lat: float
        lon: float
        color: str = 'yellow'

    LAT0, LON0 = -33.7200, 150.6800
    KUZEY = math.pi / 2.0   # ENU heading = kuzeye bak

    def kuzey_duba(mesafe_m, dogu_kayma_m=0.0):
        """Tekneden `mesafe_m` kuzeyde (önünde) duba uret."""
        dlat = mesafe_m / 111000.0
        cos_lat = math.cos(math.radians(LAT0))
        dlon = dogu_kayma_m / (111000.0 * cos_lat)
        return SahteDuba(LAT0 + dlat, LON0 + dlon)

    amir = GuvenlikAmiri()
    plan = {'valid': True, 'lane_sign': 1, 'engel_yok': False}
    t = 0.0

    def cagir(engeller, koridor_gorunur, kayip_s, turn=100.0, speed=650.0):
        global t
        t += 0.1
        return amir.degerlendir(plan, turn, speed, engeller,
                                LAT0, LON0, KUZEY, koridor_gorunur, kayip_s, t)

    print("=== L6 Guvenlik Amiri smoke-test ===\n")

    # Senaryo 1: engel yok, koridor gorunur -> Tier 0 (passthrough)
    r = cagir([], True, 0.0)
    print(f"[1] Engel yok        -> tier={r['tier']} turn={r['turn']:.0f} "
          f"speed={r['speed']:.0f} req={r['state_request']}")
    assert r['tier'] == 0 and abs(r['turn'] - 100.0) < 1e-6

    # Senaryo 2: engel 4.5m önde (sag tarafta) -> Tier 1 reaktif (sola kacis)
    r = None
    for _ in range(20):
        r = cagir([kuzey_duba(4.5, dogu_kayma_m=1.0)], True, 0.0)
    print(f"[2] Engel 4.5m sagda -> tier={r['tier']} turn={r['turn']:.0f} "
          f"(>100 sola kacis) speed={r['speed']:.0f} "
          f"kacis_yon={r['kacis_yonu']:+.0f}")
    assert r['tier'] == 1 and r['kacis_yonu'] > 0 and r['turn'] > 100.0
    assert r['speed'] < 650.0  # yavasladi

    # Senaryo 3: engel uzaklasti (6m) -> histerezis ile Tier 0'a dön
    r = None
    for _ in range(20):
        r = cagir([kuzey_duba(6.0)], True, 0.0)
    print(f"[3] Engel 6.0m       -> tier={r['tier']} (histerezis cikis) "
          f"turn={r['turn']:.0f}")
    assert r['tier'] == 0

    # Senaryo 4: engel 2.0m önde + 0.5s teyit -> Tier 2 kontrollu REVERSE
    r = None
    for _ in range(10):  # ~1.0s -> 0.5s teyit gecikmesi asilir
        r = cagir([kuzey_duba(2.0)], True, 0.0)
    print(f"[4] Engel 2.0m önde  -> tier={r['tier']} reverse={r['reverse_active']} "
          f"faz={r['faz']} req={r['state_request']} motor={r['motor_cmd']}")
    assert r['tier'] == 2 and r['reverse_active'] and r['state_request'] == 5

    # Senaryo 5: reverse fazlari ilerlesin (kilitli, ~6.2s+) -> tamamlanip Tier 0
    fazlar = []
    for _ in range(70):  # ~7s
        r = cagir([kuzey_duba(2.0)], True, 0.0)
        if r['faz'] is not None:
            fazlar.append(r['faz'])
    print(f"[5] Reverse fazlari  -> gorulen={sorted(set(fazlar))} "
          f"son_tier={r['tier']}")
    assert set(fazlar) == {1, 2, 3, 4}

    # Reverse kilitli manevra tamamlaninca (engel temizlenmis) Tier 0'a dönmeli
    amir2 = GuvenlikAmiri()
    t2 = 100.0
    # once reverse'e sok (engel 2m, 0.5s teyit)
    rr = None
    for _ in range(10):
        t2 += 0.1
        rr = amir2.degerlendir(plan, 0.0, 650.0, [kuzey_duba(2.0)],
                               LAT0, LON0, KUZEY, True, 0.0, t2)
    assert rr['tier'] == 2  # reverse'e girdi
    # engel temizlendi; kilitli manevra ~6.2s sonunda tamamlanip Primary'e dönmeli
    for _ in range(70):  # ~7s
        t2 += 0.1
        rr = amir2.degerlendir(plan, 100.0, 650.0, [],
                               LAT0, LON0, KUZEY, True, 0.0, t2)
    print(f"[6] Reverse sonrasi  -> tier={rr['tier']} (Primary'e dönus)")
    assert rr['tier'] == 0

    # Senaryo 7: koridor kaybi kademeleri (Tier 3)
    amir3 = GuvenlikAmiri()
    r_k1 = amir3.degerlendir(plan, 80.0, 650.0, [], LAT0, LON0, KUZEY,
                             False, 6.0, 200.0)
    r_k2 = amir3.degerlendir(plan, 80.0, 650.0, [], LAT0, LON0, KUZEY,
                             False, 10.0, 200.5)
    r_k3 = amir3.degerlendir(plan, 80.0, 650.0, [], LAT0, LON0, KUZEY,
                             False, 35.0, 201.0)
    print(f"[7] Koridor kaybi    -> k1(6s):tier={r_k1['tier']} kademe={r_k1['kademe']} "
          f"req={r_k1['state_request']} | "
          f"k2(10s):kademe={r_k2['kademe']} req={r_k2['state_request']} | "
          f"k3(35s):kademe={r_k3['kademe']} req={r_k3['state_request']}")
    assert r_k1['kademe'] == 1 and r_k1['state_request'] is None
    assert r_k2['kademe'] == 2 and r_k2['state_request'] == 4   # STATE_ROTATE
    assert r_k3['kademe'] == 3 and r_k3['state_request'] == 3   # STATE_FINISH

    # Koridor geri gelince Tier 0'a dön
    r_geri = amir3.degerlendir(plan, 80.0, 650.0, [], LAT0, LON0, KUZEY,
                               True, 0.0, 201.5)
    print(f"[8] Koridor geldi    -> tier={r_geri['tier']} (kurtarma bitti)")
    assert r_geri['tier'] == 0

    print("\n=== TUM ASSERT'LER GECTI ===")
