"""YOLOv8 inference sarmalayicisi (KTR §3.2.2 + §5.4.1).

Mevcut duba_data.yaml: class 0=engel_dubasi (sari), 1=koridor_dubasi (turuncu).
Model ile gelen Results nesnesi orijinal Ultralytics formatinda doner —
caller bbox xyxy + class + conf okumayi kendi yapar.

Eski yer: gorev1_otonom.py self.yolo_model = YOLO(...) + camera_callback'te
self.yolo_model(rgb_image, ...) cagrisi.
"""
from ultralytics import YOLO


class YoloInference:
    """YOLOv8 model yukleyici + inference sarmalayici.

    Args:
        model_path: .pt dosyasi yolu (genelde 'yolov8_duba.pt')
        default_conf: tespit minimum guven (camera_callback gating ile uyumlu)
        verbose: ultralytics ic loglarini bastir (genelde False)
    """

    def __init__(self, model_path, default_conf=0.5, verbose=False):
        self.model_path = model_path
        self.default_conf = default_conf
        self.verbose = verbose
        self._model = YOLO(model_path)

    def tespit(self, image, conf=None, classes=None):
        """Inference cagrisi. image: ndarray (BGR veya RGB, ultralytics
        kendisi handle eder).

        Returns: ultralytics Results listesi (genelde [r0])."""
        if conf is None:
            conf = self.default_conf
        kwargs = {'conf': conf, 'verbose': self.verbose}
        if classes is not None:
            kwargs['classes'] = classes
        return self._model(image, **kwargs)

    @property
    def model(self):
        """Ham YOLO nesnesi (gerekli ozel cagrilar icin)."""
        return self._model
