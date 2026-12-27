"""RF-DETR Nano vehicle detector running on ONNX Runtime (no PyTorch needed)."""

import urllib.request
from pathlib import Path

import cv2
import numpy as np

MODEL_URL = (
    "https://huggingface.co/onnx-community/rfdetr_nano-ONNX/"
    "resolve/main/onnx/model.onnx"
)
DEFAULT_MODEL = Path(__file__).parent / "models" / "rfdetr_nano.onnx"
INPUT_SIZE = 384

# COCO category ids that count as a vehicle ahead.
VEHICLE_CLASSES = {3: "car", 4: "motorcycle", 6: "bus", 8: "truck"}

_MEAN = np.array([0.485, 0.456, 0.406], np.float32)
_STD = np.array([0.229, 0.224, 0.225], np.float32)


def download_model(path: Path = DEFAULT_MODEL) -> Path:
    """Fetch the Apache-2.0 model on first use (about 108 MB)."""
    path = Path(path)
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        print(f"Downloading RF-DETR Nano to {path}")
        partial = path.with_suffix(".part")
        urllib.request.urlretrieve(MODEL_URL, partial)
        partial.replace(path)
    return path


class VehicleDetector:
    """Detect vehicles inside a crop around the road ahead.

    Cropping keeps distant cars large enough for the small network input.
    """

    def __init__(self, model_path=None, threads: int = 0, score_threshold=0.2):
        import onnxruntime as ort

        options = ort.SessionOptions()
        options.intra_op_num_threads = threads
        wanted = ["CUDAExecutionProvider", "CPUExecutionProvider"]
        available = ort.get_available_providers()
        self.session = ort.InferenceSession(
            str(model_path or download_model()),
            options,
            providers=[p for p in wanted if p in available],
        )
        self.provider = self.session.get_providers()[0]
        self.score_threshold = score_threshold

    def __call__(self, frame_bgr: np.ndarray, crop) -> np.ndarray:
        """Return rows of (x0, y0, x1, y1, score, class_id) in frame pixels."""
        x0, y0, x1, y1 = crop
        width, height = x1 - x0, y1 - y0
        shrink = width > INPUT_SIZE
        image = cv2.resize(
            frame_bgr[y0:y1, x0:x1],
            (INPUT_SIZE, INPUT_SIZE),
            interpolation=cv2.INTER_AREA if shrink else cv2.INTER_LINEAR,
        )[:, :, ::-1]
        tensor = (image.astype(np.float32) / 255.0 - _MEAN) / _STD
        boxes, logits = self.session.run(
            ["pred_boxes", "logits"],
            {"pixel_values": tensor.transpose(2, 0, 1)[None]},
        )
        class_ids = np.array(list(VEHICLE_CLASSES))
        scores = 1.0 / (1.0 + np.exp(-logits[0][:, class_ids]))
        best = scores.max(axis=1)
        keep = best > self.score_threshold
        cx, cy, w, h = boxes[0][keep].T
        return np.column_stack(
            [
                x0 + (cx - w / 2) * width,
                y0 + (cy - h / 2) * height,
                x0 + (cx + w / 2) * width,
                y0 + (cy + h / 2) * height,
                best[keep],
                class_ids[scores[keep].argmax(axis=1)],
            ]
        ).astype(np.float32)
