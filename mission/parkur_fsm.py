"""ParkurFSM — Parkur (P1/P2/P3) ust durum makinesi (KTR §4.5).

Sartname §5.5.2.2: parkurlar arasi gecisin kullanici girisi olmadan
OTOMATIK yapilmasi zorunlu. KTR §4.5 her gecis icin coklu kosul tanimladi:

P1 → P2 gecisi (2 kosul):
  1) Son P1 koordinatinin kabul yariciapi (varsayilan 5m) icine girilmis
  2) Sahnedeki turuncu duba sayisi artmis (P2 koridoruna girildiginin
     onayi; sadece koord ulasmasi tek basina yetersiz)

P2 → P3 gecisi (3 kosul):
  1) Tum P2 koordinatlarina ulasilmis
  2) Son gecis kapisinin arkasina gecildigi onaylanmis (GateTracker.gate_count
     belirli esige ulasti veya son kapi passed=True)
  3) Hedef renk etiketinin sisteme yuklu olmasi (kamikaze_target_color != None)

Bu coklu kosul yapisi, gecisin yanlis zamanda tetiklenmesini onler
(sahaya cikmadan once kritik!).

Mevcut kod sadece waypoint listesini sirayla geciyordu — "parkur" kavrami
yoktu. Bu modul waypoint dosyasina parkur etiketi (1/2/3) ekleyip explicit
parkur izleme + dogrulamali gecis saglar.
"""
from common.geodetic import gps_distance


class ParkurFSM:
    """Ust durum makinesi: aktif parkuru takip eder ve KTR §4.5 cok-kosullu
    gecisini tetikler."""

    PARKUR_P1 = 1
    PARKUR_P2 = 2
    PARKUR_P3 = 3
    PARKUR_BITTI = 4

    def __init__(self, waypoint_list, tolerance_m=5.0, logger=None):
        """
        Args:
            waypoint_list: gn_waypoints.json icerigi. Her wp'de opsiyonel
                'parkur' alani (1/2/3) bekler. Yoksa otomatik etiketle:
                  - GN1-GN4 = P1, GN5-... = P2 (KTR Sekil 14-17 tipik dizilim)
            tolerance_m: kabul yariciapi
            logger: ROS 2 logger (opsiyonel, get_logger())
        """
        self.tolerance_m = tolerance_m
        self.logger = logger
        self.waypoint_list = waypoint_list
        self._auto_label_waypoints()
        self.current_parkur = self.PARKUR_P1
        # P1->P2 gecis dogrulamasi icin: gecis aninda turuncu sayisini hatirla
        self._orange_count_at_p1_end = None
        self._p2_orange_min_increase = 2  # P2'de en az 2 ek turuncu duba

    def _auto_label_waypoints(self):
        """Waypoint'lere 'parkur' alani yoksa otomatik ata.

        Yarisma protokolu (Sartname §5.5.3): YKI sadece GN1-GN5 noktalarini
        IDA'ya verir. Bu 5 nokta arasi gecis:
          - GN1-GN4 = Parkur 1 (kenar duba koridoru)
          - GN5     = Parkur 2 sonu (engel koridorunun cikis noktasi)
          - GN6+    = (yoksa) Parkur 3 kamikaze; yarismada genelde gn_waypoints.json
                      icinde olmaz, bunun yerine ParkurFSM check_transitions
                      icinde hedef rengi varsa P3 tetigi otomatik gelir.

        Sanal gecis kapilari GN4-GN5 arasinda olusur ama waypoint listesine
        EKLENMEZ — KAPI#N olarak ayri etiketlenir (sira sayilmaz, sadece
        Pure Pursuit hedefi olarak override edilir).
        """
        for wp in self.waypoint_list:
            if 'parkur' not in wp:
                isim = wp.get('isim', '')
                if isim.startswith('GN'):
                    try:
                        n = int(isim[2:])
                        if n <= 4:
                            wp['parkur'] = self.PARKUR_P1
                        elif n == 5:
                            wp['parkur'] = self.PARKUR_P2  # P2 son WP (cikis)
                        else:
                            wp['parkur'] = self.PARKUR_P3
                    except ValueError:
                        wp['parkur'] = self.PARKUR_P1
                else:
                    wp['parkur'] = self.PARKUR_P1

    # ----------------------------------------------------------
    # Sorgu API
    # ----------------------------------------------------------

    def get_waypoint_parkur(self, wp_index):
        """Bir waypoint hangi parkura ait? (1/2/3)"""
        if 0 <= wp_index < len(self.waypoint_list):
            return self.waypoint_list[wp_index].get('parkur', self.PARKUR_P1)
        return self.PARKUR_BITTI

    def is_p2_active(self):
        return self.current_parkur == self.PARKUR_P2

    def is_p3_active(self):
        return self.current_parkur == self.PARKUR_P3

    def is_last_waypoint_of_parkur(self, wp_index):
        """Bu waypoint kendi parkurunun son waypoint'i mi? (gecis tetigi icin)"""
        if wp_index >= len(self.waypoint_list):
            return False
        this_parkur = self.get_waypoint_parkur(wp_index)
        if wp_index + 1 >= len(self.waypoint_list):
            return True  # En son waypoint
        next_parkur = self.get_waypoint_parkur(wp_index + 1)
        return this_parkur != next_parkur

    # ----------------------------------------------------------
    # Gecis tetigi (her tick'te cagrilir)
    # ----------------------------------------------------------

    def check_transitions(self, current_wp_index, boat_lat, boat_lon,
                          buoy_map, gate_tracker, target_renk_loaded):
        """KTR §4.5 cok-kosullu gecisleri kontrol et. Gecis varsa
        current_parkur'u guncelle ve True dondur. Aksi takdirde False.

        Args:
            current_wp_index: aktif waypoint indexi
            boat_lat, boat_lon: tekne GPS
            buoy_map: BuoyMap (turuncu sayimi icin)
            gate_tracker: GateTracker (gate_count + son kapi icin)
            target_renk_loaded: bool, kamikaze hedef rengi yuklu mu

        Returns:
            True: gecis tetiklendi (yeni parkura gecildi)
            False: gecis kosulu saglanmadi veya zaten bitti
        """
        if self.current_parkur == self.PARKUR_BITTI:
            return False
        if current_wp_index >= len(self.waypoint_list):
            return False

        # === P1 → P2 GECISI (KTR §4.5 yumusatilmis 2-kosullu) ===
        # Eski tasarim: GN4 + turuncu sayisi +2 artis. Sorun: bot hizli geciyor,
        # 2 yeni turuncu yakalanamayabilir → P2 tetiklenmez.
        # Yeni tasarim: GN4 + EN AZ 1 SARI ENGEL GORULDU. Sari sadece P2'de
        # bulunur (KTR §5.2), dolayisiyla sari = P2 girisinin guvenilir kaniti.
        if self.current_parkur == self.PARKUR_P1:
            # Kosul 1: P1'in son waypoint'inin kabul yariciapi
            if not self._is_last_p1_wp_reached(current_wp_index, boat_lat, boat_lon):
                return False
            # Kosul 2: Sari engel goruldu mu (P2'nin kesin gostergesi)
            yellow_n = len(buoy_map.get_obstacles())
            if yellow_n >= 1:
                self.current_parkur = self.PARKUR_P2
                if self.logger:
                    self.logger.info(
                        f" PARKUR GECISI: P1 → P2 (GN4 gecildi + "
                        f"{yellow_n} sari engel goruldu, KTR §5.2 onayli)")
                return True
            return False

        # === P2 → P3 GECISI (KTR §4.5 3-kosullu) ===
        if self.current_parkur == self.PARKUR_P2:
            # Kosul 1: Tum P2 koordinatlarina ulasildi
            if not self._all_p2_wps_reached(current_wp_index):
                return False
            # Kosul 2: Son kapi gecildi (gate_count >= 1 minimum)
            if gate_tracker.gate_count < 1:
                if self.logger:
                    self.logger.warn(
                        "[ParkurFSM] P2 koord tamam ama gate_count=0! "
                        "P3 gecisi bekleniyor (kapi dogrulamasi)")
                return False
            # Kosul 3: Hedef renk yuklu
            if not target_renk_loaded:
                if self.logger:
                    self.logger.warn(
                        "[ParkurFSM] P2 tamam ama hedef renk YOK. P3 atlandi "
                        "(KTR §4.5: 'hedef renk yuklu olmali')")
                self.current_parkur = self.PARKUR_BITTI
                return True
            # Tum kosullar tamam!
            self.current_parkur = self.PARKUR_P3
            if self.logger:
                self.logger.info(
                    f" PARKUR GECISI: P2 → P3 KAMIKAZE "
                    f"(gate_count={gate_tracker.gate_count}, hedef renk yuklu)")
            return True

        return False

    def _is_last_p1_wp_reached(self, current_wp_index, boat_lat, boat_lon):
        """P1'in son waypoint'ine ulasildi mi?"""
        # P1'in son waypoint indexini bul
        last_p1_idx = -1
        for i, wp in enumerate(self.waypoint_list):
            if wp.get('parkur', self.PARKUR_P1) == self.PARKUR_P1:
                last_p1_idx = i
        if last_p1_idx < 0:
            return True  # P1 yoksa zaten gecildi say
        if current_wp_index <= last_p1_idx:
            wp = self.waypoint_list[last_p1_idx]
            d = gps_distance(boat_lat, boat_lon, wp['lat'], wp['lon'])
            return d < self.tolerance_m * 1.5  # biraz gevsek (tekrar atlamasin)
        return True  # current_wp_index P1'i gecmis

    def _all_p2_wps_reached(self, current_wp_index):
        """Tum P2 waypoint'lerine ulasildi mi? (current_wp_index P2'nin
        sonunu gecmis olmali)"""
        last_p2_idx = -1
        for i, wp in enumerate(self.waypoint_list):
            if wp.get('parkur', self.PARKUR_P1) == self.PARKUR_P2:
                last_p2_idx = i
        if last_p2_idx < 0:
            return True
        return current_wp_index > last_p2_idx

    def get_stats(self):
        return {
            'current_parkur': self.current_parkur,
            'p1_orange_count_at_end': self._orange_count_at_p1_end,
        }
