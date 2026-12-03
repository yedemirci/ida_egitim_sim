"""Kamera MP4 + bbox yazici (Sartname §5.5.4.3.5 Dosya 1 + KTR §3.2.4).

Iki backend (lazy init, ilk frame'de secilir):
  1. ffmpeg subprocess + libx264 + fragmented MP4 (askiya alinsa bile
     dosya acilabilir, Windows Media Player'da oynar).
  2. cv2.VideoWriter (avc1/H264/mp4v fallback) — ffmpeg yoksa.

Eski yer: gorev1_otonom.py MP4 init + write blogu (camera_callback) +
_cleanup_loggers.

Frame'ler caller tarafindan **YOLO bbox + OSD + mini-harita cizilmis halde**
verilir; bu modul sadece encoder.
"""
import shutil
import subprocess

import cv2


class KameraMp4Yazici:
    """MP4+bbox video kayit — ffmpeg/libx264 primary, cv2 fallback."""

    CV2_CODEC_CANDIDATES = ['avc1', 'H264', 'mp4v']

    def __init__(self, file_path, fps=15, logger=None):
        self.path = file_path
        self.fps = fps
        self._logger = logger

        self._ffmpeg_available = shutil.which('ffmpeg') is not None
        self._backend = None    # 'ffmpeg' | 'cv2' | 'none' (ilk frame'de set)
        self._ffmpeg_proc = None  # subprocess.Popen
        self._cv2_writer = None   # cv2.VideoWriter
        self._released = False

        if logger is not None:
            if self._ffmpeg_available:
                logger.info(f"📹 MP4+bbox: {file_path}  (ffmpeg + libx264)")
            else:
                logger.warn(
                    f"📹 MP4+bbox: {file_path}  (cv2 mp4v fallback)\n"
                    "   ⚠️  ffmpeg PATH'de yok — Windows'ta acilmayabilir.\n"
                    "   Kurulum: sudo apt install ffmpeg")

    def _init_backend(self, w, h):
        """Ilk frame geldiginde backend sec (ffmpeg → cv2 → none)."""
        # 1. Tercih: ffmpeg
        if self._ffmpeg_available:
            try:
                self._ffmpeg_proc = subprocess.Popen([
                    'ffmpeg', '-y', '-hide_banner', '-loglevel', 'error',
                    '-f', 'rawvideo', '-pix_fmt', 'bgr24',
                    '-s', f'{w}x{h}', '-r', str(self.fps),
                    '-i', '-',
                    '-c:v', 'libx264', '-preset', 'ultrafast',
                    '-crf', '23', '-pix_fmt', 'yuv420p',
                    # fragmented MP4: askiya alinsa/kesilse bile acilir
                    '-movflags', '+frag_keyframe+empty_moov+default_base_moof',
                    self.path,
                ], stdin=subprocess.PIPE)
                self._backend = 'ffmpeg'
                if self._logger:
                    self._logger.info(
                        f"📹 MP4 backend: ffmpeg/libx264 "
                        f"({w}x{h} @ {self.fps} FPS, fragmented)")
                return
            except (OSError, subprocess.SubprocessError) as e:
                if self._logger:
                    self._logger.warn(f"ffmpeg basarisiz: {e} — cv2 fallback")
                self._ffmpeg_available = False

        # 2. Fallback: cv2.VideoWriter
        for codec_name in self.CV2_CODEC_CANDIDATES:
            fourcc = cv2.VideoWriter_fourcc(*codec_name)
            writer = cv2.VideoWriter(self.path, fourcc, self.fps, (w, h))
            if writer.isOpened():
                self._cv2_writer = writer
                self._backend = 'cv2'
                if self._logger:
                    self._logger.info(
                        f"📹 MP4 backend: cv2/{codec_name} "
                        f"({w}x{h} @ {self.fps} FPS)")
                return
            writer.release()

        # 3. Hicbiri olmadi
        if self._logger:
            self._logger.error(
                "❌ Hicbir MP4 backend acilamadi — kayit devre disi")
        self._backend = 'none'

    def write_frame(self, cv_image):
        """Kareye ham BGR cv_image yaz. Ilk cagrida backend init olur."""
        if self._backend is None:
            h, w = cv_image.shape[:2]
            self._init_backend(w, h)

        if self._backend == 'ffmpeg' and self._ffmpeg_proc is not None:
            try:
                self._ffmpeg_proc.stdin.write(cv_image.tobytes())
            except (BrokenPipeError, OSError, ValueError):
                pass  # ffmpeg kapanmis olabilir (cleanup sirasinda)
        elif self._backend == 'cv2' and self._cv2_writer is not None:
            self._cv2_writer.write(cv_image)

    def release(self):
        """Idempotent kapatma. ffmpeg stdin kapat → wait/kill, cv2 release."""
        if self._released:
            return
        try:
            if self._backend == 'ffmpeg' and self._ffmpeg_proc is not None:
                try:
                    self._ffmpeg_proc.stdin.close()
                except Exception:
                    pass
                try:
                    self._ffmpeg_proc.wait(timeout=5)
                    print(f"\n📹 MP4 release tamam (ffmpeg): {self.path}",
                          flush=True)
                except subprocess.TimeoutExpired:
                    self._ffmpeg_proc.kill()
                    print("\n⚠️  MP4 ffmpeg timeout — kill edildi", flush=True)
            elif self._backend == 'cv2' and self._cv2_writer is not None:
                self._cv2_writer.release()
                print(f"\n📹 MP4 release tamam (cv2): {self.path}", flush=True)
        except Exception as e:
            print(f"\n⚠️  MP4 release hata: {e}", flush=True)
        self._released = True
