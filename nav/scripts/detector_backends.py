"""Detection backends: the Raspberry Pi's Hailo AI HAT, or the CPU.

`YOLO(model_path)` here is a drop-in for `from ultralytics import YOLO`.
It returns an object with the two things the rest of the code uses,
`.predict(source=frame, conf=..., ...)` and `.names`, so every script that
detects (obstacle_demo.py, lawnmower_with_detection.py, eval_detection.py,
detection_worker.py) works unchanged whichever backend is behind it.

By default (`auto`) it uses the HAT when it can, and checks it first:
  1. If there's no sign of a HAT (no /dev/hailo* device, no hailo_platform
     package, no PAWS_HEF), it quietly uses the CPU model. Laptops land here.
  2. Otherwise it loads a compiled YOLOv8 model onto the HAT. A .hef is
     compiled for one chip (Hailo-8L or Hailo-8), so the wrong one won't
     load; it tries the models in /usr/share/hailo-models in turn.
  3. SELF-CHECK. The HAT code could not be tested against a real HAT when it
     was written, and a wrong box format would not raise an error: the HAT
     would just return wrong boxes. So before trusting it, the same sample
     photo (the bus photo that ships with ultralytics) goes through the HAT
     and through the CPU model, and the HAT is used only if it finds the
     CPU's confident detections (same class, overlapping box). If not, it
     says so and uses the CPU.
  4. If the HAT fails later (a HailoRT error, an unexpected output format),
     it warns once and falls back to the CPU for the rest of the run.

Settings (environment variables):
    PAWS_BACKEND=auto (default) | cpu | hailo
        cpu    never touch the HAT.
        hailo  HAT only, fail loudly, and no self-check unless
               PAWS_HAILO_VALIDATE=1 (this is what hailo_check.py uses).
    PAWS_HAILO_VALIDATE=0   skip the self-check in auto mode (not advised).
    PAWS_HEF=/path/model.hef   use this compiled model.
    PAWS_HAILO_CHECK_IMAGE=/path/photo.jpg   use a different photo for the self-check.

The HAT runs a compiled model from Hailo's model zoo (YOLOv8s on the
installed set), not our yolov8n.pt, so results differ slightly from the CPU
path. Re-run the confusion matrix with whichever backend the demo uses.
"""

import atexit
import glob
import importlib.util
import os
import sys
import types

import numpy as np
from PIL import Image

# So `paws_nav` resolves whichever directory the importing script is run from.
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paws_nav.detection_geometry import PAD_VALUE, agreement, letterbox_params, nms_output_to_boxes  # noqa: E402

COCO80 = [
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat", "traffic light",
    "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat", "dog", "horse", "sheep", "cow",
    "elephant", "bear", "zebra", "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee",
    "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove", "skateboard", "surfboard",
    "tennis racket", "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple",
    "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
    "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse", "remote", "keyboard",
    "cell phone", "microwave", "oven", "toaster", "sink", "refrigerator", "book", "clock", "vase",
    "scissors", "teddy bear", "hair drier", "toothbrush",
]
HEF_DIR = "/usr/share/hailo-models"
_LOG = "[detector]"


class _Item:
    """The two bits of a torch tensor the callers use."""

    def __init__(self, value):
        self._value = value

    def item(self):
        return self._value

    def tolist(self):
        return self._value


class _Box:
    """Looks like one ultralytics result box: box.cls[0].item(), box.conf[0].item(), box.xyxy[0].tolist()."""

    def __init__(self, class_id, score, xyxy):
        self.cls, self.conf, self.xyxy = [_Item(class_id)], [_Item(score)], [_Item(list(xyxy))]


def _cpu(model_path):
    from ultralytics import YOLO as UltralyticsYOLO

    return UltralyticsYOLO(model_path)


def find_hefs():
    """Compiled YOLOv8 detection models installed by hailo-all, best first."""
    paths = [p for p in glob.glob(os.path.join(HEF_DIR, "*.hef"))
             if "yolov8" in os.path.basename(p) and not any(x in os.path.basename(p) for x in ("seg", "pose"))]

    def rank(path):
        name = os.path.basename(path)
        return next((i for i, tag in enumerate(("yolov8s", "yolov8m", "yolov8n")) if tag in name), 9), name

    return sorted(paths, key=rank)


class HailoYolo:
    """A compiled YOLO model running on the Hailo AI HAT, with the model-like interface described above."""

    names = {i: n for i, n in enumerate(COCO80)}

    def __init__(self, hef_path, fallback=None):
        try:
            from hailo_platform import (HEF, ConfigureParams, FormatType, HailoStreamInterface, InferVStreams,
                                        InputVStreamParams, OutputVStreamParams, VDevice)
        except ImportError as e:
            raise RuntimeError("hailo_platform isn't installed: `sudo apt install hailo-all` on the Pi") from e

        self.hef_path = hef_path
        self._fallback_factory, self._fallback, self._using_fallback = fallback, None, False
        self.last_raw = None
        self._closed = False
        self._hef = HEF(hef_path)
        self._target = VDevice()
        params = ConfigureParams.create_from_hef(self._hef, interface=HailoStreamInterface.PCIe)
        self._network_group = self._target.configure(self._hef, params)[0]
        network_params = self._network_group.create_params()
        in_info = self._hef.get_input_vstream_infos()[0]
        self._in_name, (self._in_h, self._in_w) = in_info.name, tuple(in_info.shape[:2])
        self._out_name = self._hef.get_output_vstream_infos()[0].name
        in_params = InputVStreamParams.make(self._network_group, format_type=FormatType.UINT8)
        out_params = OutputVStreamParams.make(self._network_group, format_type=FormatType.FLOAT32)
        self._pipe_cm = InferVStreams(self._network_group, in_params, out_params)
        self._pipe = self._pipe_cm.__enter__()
        self._act_cm = self._network_group.activate(network_params)
        self._act_cm.__enter__()
        atexit.register(self.close)

    def close(self):
        if self._closed:
            return
        self._closed = True
        for cm in (self._act_cm, self._pipe_cm):
            try:
                cm.__exit__(None, None, None)
            except Exception:
                pass
        try:
            self._target.release()
        except Exception:
            pass

    def _cpu_model(self):
        if self._fallback is None:
            self._fallback = self._fallback_factory()
        return self._fallback

    def predict(self, source, **kwargs):
        if self._using_fallback:
            return self._cpu_model().predict(source=source, **kwargs)
        try:
            return self._predict_hailo(source, kwargs.get("conf", 0.25))
        except Exception as e:
            if self._fallback_factory is None:
                raise
            print(f"{_LOG} WARNING: Hailo inference failed ({type(e).__name__}: {e}); "
                  f"using the CPU model for the rest of this run.")
            self._using_fallback = True
            return self._cpu_model().predict(source=source, **kwargs)

    def _predict_hailo(self, frame_bgr, conf_floor):
        height, width = frame_bgr.shape[:2]
        scale, pad_x, pad_y, new_w, new_h = letterbox_params(width, height, self._in_w, self._in_h)
        rgb = np.ascontiguousarray(frame_bgr[:, :, ::-1])
        canvas = np.full((self._in_h, self._in_w, 3), PAD_VALUE, dtype=np.uint8)
        canvas[pad_y:pad_y + new_h, pad_x:pad_x + new_w] = np.array(Image.fromarray(rgb).resize((new_w, new_h), Image.BILINEAR))

        self.last_raw = self._pipe.infer({self._in_name: np.expand_dims(canvas, 0)})
        out = self.last_raw[self._out_name] if isinstance(self.last_raw, dict) else self.last_raw
        if isinstance(out, (list, tuple)) and len(out) == 1 and isinstance(out[0], (list, tuple, np.ndarray)):
            out = out[0]  # drop the batch dimension
        if not isinstance(out, (list, tuple, np.ndarray)) or len(out) != len(COCO80):
            raise RuntimeError(f"unexpected Hailo output: expected one entry per COCO class ({len(COCO80)}), got "
                               f"{type(out).__name__} of length {len(out) if hasattr(out, '__len__') else '?'}")
        boxes = nms_output_to_boxes(out, self._in_w, self._in_h, scale, pad_x, pad_y, width, height, conf_floor)
        return [types.SimpleNamespace(boxes=[_Box(c, s, xyxy) for c, s, xyxy in boxes])]


def _hailo_device_present():
    return bool(glob.glob("/dev/hailo*"))


def _hailo_importable():
    if "hailo_platform" in sys.modules:
        return True
    try:
        return importlib.util.find_spec("hailo_platform") is not None
    except (ImportError, ValueError):
        return False


def _sample_image():
    override = os.environ.get("PAWS_HAILO_CHECK_IMAGE")
    if override and os.path.exists(override):
        return override
    try:
        import ultralytics

        path = os.path.join(os.path.dirname(ultralytics.__file__), "assets", "bus.jpg")
        return path if os.path.exists(path) else None
    except ImportError:
        return None


def _detections(model, frame_bgr, conf=0.35):
    out = []
    for box in model.predict(source=frame_bgr, verbose=False, conf=conf)[0].boxes:
        out.append((model.names[int(box.cls[0].item())], float(box.conf[0].item()), tuple(box.xyxy[0].tolist())))
    return out


_VALIDATED = {}  # hef path -> (ok, message), so a process checks each model once


def validate_hailo(hailo_model, model_path):
    """Run a sample photo through the HAT and the CPU and see if they agree.
    Returns (ok, message)."""
    key = hailo_model.hef_path
    if key in _VALIDATED:
        return _VALIDATED[key]
    result = _validate_hailo(hailo_model, model_path)
    _VALIDATED[key] = result
    return result


def _validate_hailo(hailo_model, model_path):
    image_path = _sample_image()
    if image_path is None:
        return False, "no sample photo found to check the HAT against"
    frame = np.ascontiguousarray(np.array(Image.open(image_path).convert("RGB"))[:, :, ::-1])
    cpu_dets = _detections(_cpu(model_path), frame)
    hailo_dets = _detections(hailo_model, frame)
    if getattr(hailo_model, "_using_fallback", False):
        return False, "the HAT failed during the check"  # its results above came from the CPU, so they prove nothing
    matched, total, extra = agreement(cpu_dets, hailo_dets)
    if total == 0:
        return False, "the CPU model found nothing on the sample photo, so there is nothing to compare"
    detail = f"found {matched} of the CPU's {total} confident detections on the sample photo, plus {extra} extra"
    return matched >= 0.8 * total and extra <= 3, detail


def YOLO(model_path, backend=None, hef=None, validate=None):  # noqa: N802 -- mirrors ultralytics' YOLO name on purpose
    """Drop-in for ultralytics' YOLO(model_path). See the module docstring."""
    backend = (backend or os.environ.get("PAWS_BACKEND") or "auto").strip().lower()
    if backend not in ("cpu", "auto", "hailo"):
        raise ValueError(f"PAWS_BACKEND must be auto, cpu or hailo, not {backend!r}")
    if backend == "cpu":
        return _cpu(model_path)

    explicit = hef or os.environ.get("PAWS_HEF")
    if backend == "auto" and not (explicit or _hailo_device_present() or _hailo_importable()):
        print(f"{_LOG} CPU backend (no Hailo AI HAT found)")
        return _cpu(model_path)

    env_validate = os.environ.get("PAWS_HAILO_VALIDATE")
    if validate is None:
        validate = (env_validate != "0") if backend == "auto" else (env_validate == "1")

    candidates = [explicit] if explicit else find_hefs()
    errors = []
    if not candidates:
        errors.append(f"no YOLOv8 .hef found in {HEF_DIR} (install hailo-all, or set PAWS_HEF)")
    for path in candidates:
        try:
            model = HailoYolo(path, fallback=lambda: _cpu(model_path))
        except Exception as e:
            errors.append(f"{path}: {e}")
            continue
        if not validate:
            print(f"{_LOG} Hailo AI HAT backend: {path}")
            return model
        print(f"{_LOG} checking the Hailo AI HAT against the CPU on a sample photo...")
        ok, message = validate_hailo(model, model_path)
        if ok:
            print(f"{_LOG} Hailo AI HAT backend: {path} (self-check passed: {message})")
            return model
        model.close()
        errors.append(f"{path}: self-check failed ({message})")
    detail = "; ".join(errors)
    if backend == "hailo":
        raise RuntimeError(f"Could not start the Hailo backend: {detail}")
    print(f"{_LOG} Not using the Hailo AI HAT ({detail}); using the CPU model.")
    return _cpu(model_path)
