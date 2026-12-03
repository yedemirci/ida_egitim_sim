"""DairseselTarama — Koridor uzun sureli kayipta yerinde tarama (KTR §5.1/§5.2).

KTR §5.1 alintisi:
    "Kisa sureli algi kaybinda arac son guvenilir koridora doner ve
     yavaslar; tazelenme uzarsa kendi ekseni etrafinda TARAMA YAPAR,
     sonucsuz kalirsa fail-safe devreye girer."

Mevcut kodda STATE_ROTATE var ama "waypoint'e dogru don" tipinde. Bu
modul AYRI bir tarama davranisi: bot kendi ekseni etrafinda 360° doner
ve YOLO yeni bir turuncu duba ciktiginde dururverir.

Akis:
  STATE_NAVIGATE -> koridor 8s kayip -> STATE_DAIRESEL_TARAMA
  STATE_DAIRESEL_TARAMA -> turuncu duba bul -> STATE_NAVIGATE
  STATE_DAIRESEL_TARAMA -> 30s tarama bitti, hala bos -> STATE_FINISH (failsafe)
"""
import time


class DairseselTarama:
    """Yerinde 360° tarama yardimci durum yoneticisi."""

    # Esikler
    LOST_TRIGGER_S = 8.0          # koridor bu kadar surede yoksa tarama bas
    SCAN_TIMEOUT_S = 30.0          # tarama bu kadar surse failsafe tetigi
    SCAN_SPEED = 280.0             # dusuk hizda yerinde donus (sim units)
    MIN_DETECT_FRAMES = 3          # YOLO art arda bu kadar frame turuncu gormeli

    def __init__(self, logger=None):
        self.logger = logger
        self.scan_start_t = 0.0
        self.detect_counter = 0
        self.active = False

    def start(self):
        """Tarama baslat. main_node STATE_DAIRESEL_TARAMA'ya gecirdiginde
        cagrilir."""
        self.scan_start_t = time.time()
        self.detect_counter = 0
        self.active = True
        if self.logger:
            self.logger.info(
                f" DAIRSEL TARAMA basladi (KTR §5.1: koridor "
                f"{DairseselTarama.LOST_TRIGGER_S:.0f}s+ kayip)")

    def stop(self):
        self.active = False
        self.detect_counter = 0

    def should_trigger(self, vision_was_active, vision_detected, last_seen_t):
        """Main loop'tan cagrilir: tarama baslatmali miyim?"""
        if self.active:
            return False
        if not vision_was_active:
            return False  # Hic koridor gormediyse rastgele dondurme
        if vision_detected:
            return False
        return (time.time() - last_seen_t) > self.LOST_TRIGGER_S

    def step(self, vision_detected):
        """Tarama aktifken her tick'te cagrilir. Returns:
            ('motor_cmd', left, right)  — donus motoru komutu
            ('done_found', 0, 0)        — koridor bulundu, durup NAVIGATE
            ('done_timeout', 0, 0)       — taramada bos, failsafe (FINISH)
        """
        if not self.active:
            return ('motor_cmd', 0.0, 0.0)

        # Koridor goz onunde gozukmeye basladi mi?
        if vision_detected:
            self.detect_counter += 1
            if self.detect_counter >= self.MIN_DETECT_FRAMES:
                self.active = False
                if self.logger:
                    self.logger.info(" Tarama: koridor TEKRAR bulundu → NAVIGATE")
                return ('done_found', 0.0, 0.0)
        else:
            self.detect_counter = 0

        # Timeout — failsafe
        if time.time() - self.scan_start_t > self.SCAN_TIMEOUT_S:
            self.active = False
            if self.logger:
                self.logger.warn(
                    f"⚠️ Tarama {self.SCAN_TIMEOUT_S:.0f}s sonra koridor bulamadi → FAILSAFE")
            return ('done_timeout', 0.0, 0.0)

        # Yerinde sola don (sag motor ileri, sol motor geri)
        return ('motor_cmd', -self.SCAN_SPEED, self.SCAN_SPEED)
