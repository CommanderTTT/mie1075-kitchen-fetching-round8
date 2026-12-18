"""YOLO11 instance mask adapter with strict requested-class association."""
import hashlib
import json
import os
import sys
from pathlib import Path
import time

import cv2
import numpy as np

CLASSES = frozenset(("salt_jar", "mustard_bottle", "tea_box"))


class SegmentationDetector:
    """Return original-resolution candidate masks and per-image inference metadata."""

    def __init__(self, checkpoint, device="cpu", confidence=.25, image_size=640, tea_erosion=0):
        from ultralytics import YOLO

        path = Path(checkpoint).resolve(strict=True)
        self.checkpoint_sha256 = hashlib.sha256(path.read_bytes()).hexdigest()
        self.model = YOLO(str(path))
        if self.model.task != "segment" or set(self.model.names.values()) != CLASSES:
            raise ValueError("Expected a segmentation checkpoint with the three kitchen classes")
        self.options = dict(device=device, conf=confidence, imgsz=image_size,
                            retina_masks=True, verbose=False, max_det=12)
        if tea_erosion not in (0,1,2):
            raise ValueError("Expected a calibrated tea erosion of zero, one, or two pixels")
        self.tea_erosion = tea_erosion
        self.last_inference_ms = None
        self.backend_reported = False

    def detect(self, image):
        if image.ndim != 3 or image.shape[2] != 3 or image.dtype != np.uint8:
            raise ValueError("Expected an 8-bit BGR camera image")
        started = time.perf_counter()
        result = self.model.predict(image, **self.options)[0]
        self.last_inference_ms = (time.perf_counter() - started) * 1000.
        if not self.backend_reported:
            import torch
            backend = self.model.predictor.model
            device = torch.device(backend.device)
            parameter = next(backend.model.parameters(), None) if hasattr(backend.model, "parameters") else None
            provenance = dict(
                pid=os.getpid(), executable=sys.executable, python_paths=sys.path,
                torch_file=torch.__file__, torch_version=str(torch.__version__),
                compiled_cuda=torch.version.cuda, cuda_available=torch.cuda.is_available(),
                requested_device=self.options["device"], active_device=str(device),
                model_parameter_device=str(parameter.device) if parameter is not None else None,
                output_tensor_device=str(result.boxes.data.device),
                cuda_capability=list(torch.cuda.get_device_capability(device)) if device.type == "cuda" else None,
                checkpoint_sha256=self.checkpoint_sha256,
                first_prediction_ms=self.last_inference_ms,
            )
            print("MIE1075_ACTIVE_SEGMENTATION_BACKEND " + json.dumps(provenance), flush=True)
            self.backend_reported = True
        if not len(result.boxes):
            return []
        if result.masks is None or len(result.masks.data) != len(result.boxes):
            raise ValueError("SEGMENTATION_OUTPUT_MISSING")
        masks = result.masks.data.cpu().numpy() > .5
        if masks.shape[1:] != image.shape[:2]:
            raise ValueError("SEGMENTATION_MASK_UNALIGNED")
        rows = result.boxes.data.cpu().numpy()
        height, width = image.shape[:2]
        candidates = []
        for index, (row, visible) in enumerate(zip(rows, masks)):
            x0, y0 = np.floor(row[:2]).astype(int)
            x1, y1 = np.ceil(row[2:4]).astype(int)
            x0, x1 = np.clip([x0, x1], 0, width)
            y0, y1 = np.clip([y0, y1], 0, height)
            cls = result.names[int(row[-1])]
            pixels = self.tea_erosion if cls == "tea_box" else 1
            # The tea pose solver relies on visible depth edges. Preserve them
            # by default while retaining the metric geometry and support gates.
            geometry_mask = cv2.erode(visible.astype(np.uint8), np.ones((2*pixels+1,2*pixels+1), np.uint8))
            candidates.append(dict(
                candidate_id=index, bbox=[int(x0), int(y0), int(x1 - x0), int(y1 - y0)],
                confidence=float(row[-2]), **{"class": cls}, mask=geometry_mask,
                visible_mask=visible,
            ))
        return candidates

    def __call__(self, image, requested):
        if requested not in CLASSES:
            raise ValueError("UNSUPPORTED_SEGMENTATION_CLASS")
        return [candidate for candidate in self.detect(image) if candidate["class"] == requested]
