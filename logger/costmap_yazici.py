"""Costmap CSV yazici (Sartname §5.5.4.3.5 Dosya 3 + KTR §3.2.4).

1 Hz snapshot. Her tikte BuoyMap.confirmed listesinin tamami flat formatta
yazilir. Alanlar:
  timestamp, buoy_id, lat, lon, color, count, suspicious

Eski yer: gorev1_otonom.py _costmap_yaz + init blogu.
"""
import csv


class CostmapYazici:
    """1 Hz lokal costmap snapshot yazici (Sartname Dosya 3)."""

    HEADER = [
        'timestamp', 'buoy_id', 'lat', 'lon', 'color', 'count', 'suspicious',
    ]

    def __init__(self, file_path, logger=None):
        self.path = file_path
        self._file = open(file_path, 'w', newline='')
        self._writer = csv.writer(self._file)
        self._writer.writerow(self.HEADER)
        self._file.flush()
        if logger is not None:
            logger.info(f"🗺️  Costmap CSV: {file_path}")

    def write_snapshot(self, timestamp, buoys):
        """Onayli dubalar listesini bir kerede yaz.

        Args:
            timestamp: float, snapshot zamani (epoch)
            buoys: iterable of Buoy — .id, .lat, .lon, .color, .count,
                   .suspicious (varsa) ozelliklerine sahip
        """
        try:
            for b in buoys:
                self._writer.writerow([
                    f'{timestamp:.3f}',
                    b.id,
                    f'{b.lat:.8f}',
                    f'{b.lon:.8f}',
                    b.color,
                    b.count,
                    int(getattr(b, 'suspicious', False)),
                ])
            self._file.flush()
        except (ValueError, OSError):
            # Dosya kapanmis olabilir (shutdown)
            pass

    def close(self):
        """Idempotent kapatma."""
        try:
            if self._file is not None and not self._file.closed:
                self._file.close()
        except Exception:
            pass
