"""Telemetri CSV yazici (Sartname §5.5.4.3.5 Dosya 2 + KTR §3.2.4).

1 Hz, header zorunlu. Alanlar:
  timestamp, lat, lon, hiz_mps, roll_deg, pitch_deg, heading_deg,
  hiz_setpoint, yon_setpoint_deg, state

Eski yer: gorev1_otonom.py _telemetri_yaz + init blogu.
Node state'ten bagimsiz — caller tum alanlari hazirlayip write() cagirir.
"""
import csv


class TelemetriYazici:
    """1 Hz telemetri CSV yazici (Sartname Dosya 2)."""

    HEADER = [
        'timestamp', 'lat', 'lon', 'hiz_mps',
        'roll_deg', 'pitch_deg', 'heading_deg',
        'hiz_setpoint', 'yon_setpoint_deg', 'state',
    ]

    def __init__(self, file_path, logger=None):
        self.path = file_path
        self._file = open(file_path, 'w', newline='')
        self._writer = csv.writer(self._file)
        self._writer.writerow(self.HEADER)
        self._file.flush()
        if logger is not None:
            logger.info(f"📊 Telemetri CSV: {file_path}")

    def write(self, timestamp, lat, lon, hiz_mps,
              roll_deg, pitch_deg, heading_deg,
              hiz_setpoint, yon_setpoint_deg, state):
        """Tek satir telemetri yaz. Float'lar string'e formatlanir."""
        try:
            self._writer.writerow([
                f'{timestamp:.3f}',
                f'{lat:.8f}',
                f'{lon:.8f}',
                f'{hiz_mps:.3f}',
                f'{roll_deg:.2f}',
                f'{pitch_deg:.2f}',
                f'{heading_deg:.2f}',
                f'{hiz_setpoint:.1f}',
                f'{yon_setpoint_deg:.2f}',
                state,
            ])
            self._file.flush()
        except (ValueError, OSError):
            # Dosya kapanmis olabilir (shutdown)
            pass

    def close(self):
        """Idempotent kapatma (cift cagrilirsa zarar yok)."""
        try:
            if self._file is not None and not self._file.closed:
                self._file.close()
        except Exception:
            pass
