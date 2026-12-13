"""ONNX OBB inference, adapted from yolo_ros (MIT; see docs/yolo-license.txt).

The ROS package's raw [1,4+nc+1,N] decoder and class-aware polygon-IoU
NMS are preserved without its OpenCV/ROS runtime dependency. A fixed uniform
content scale uses an exact affine inverse back to the original RGB-D pixels.
MuJoCo supplies RGB already, so no BGR-to-RGB conversion is needed.
"""
# Adapted portions Copyright (c) 2025-2026 Alejandro González Cantón
# Portions Copyright (c) 2023-2026 Miguel Ángel González Santamarta
# SPDX-License-Identifier: MIT
from __future__ import annotations

import ast
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from PIL import Image

from .config import ASSETS

CLASS_NAMES = ('gj', 'sp', 'yp', 'yq')
CLASS_CATEGORIES = ('tool', 'food', 'medicine', 'instrument')
DEFAULT_MODEL = ASSETS / 'task_boxes_obb.onnx'


@dataclass
class OBB:
    cx: float
    cy: float
    w: float
    h: float
    angle: float
    confidence: float
    class_id: int

    @property
    def category(self):
        return CLASS_CATEGORIES[self.class_id]

    def corners(self):
        c, s = np.cos(self.angle), np.sin(self.angle)
        a = np.array([self.w * c, self.w * s]) * .5
        b = np.array([-self.h * s, self.h * c]) * .5
        p = np.array([self.cx, self.cy])
        return np.array([p + a + b, p - a + b, p - a - b, p + a - b])


def letterbox(rgb, size=640):
    if rgb.ndim != 3 or rgb.shape[2] != 3 or rgb.dtype != np.uint8:
        raise ValueError('YOLO expects HxWx3 uint8 RGB')
    h, w = rgb.shape[:2]
    gain = min(size / w, size / h)
    nw, nh = int(w * gain), int(h * gain)
    left, top = (size - nw) // 2, (size - nh) // 2
    padded = np.full((size, size, 3), 114, np.uint8)
    padded[top:top + nh, left:left + nw] = np.asarray(
        Image.fromarray(rgb).resize((nw, nh), Image.Resampling.BILINEAR))
    return np.ascontiguousarray(padded.transpose(2, 0, 1)[None], dtype=np.float32) / 255, gain, (left, top)


def prepare_input(rgb, size=640, content_scale=.85):
    """Uniform image-edge affine onto gray padding; retain its exact inverse.

    Avoid independently rounded resized dimensions, which change the relative
    horizontal/vertical scale and distort recovered rotated boxes.
    """
    if rgb.ndim != 3 or rgb.shape[2] != 3 or rgb.dtype != np.uint8:
        raise ValueError('YOLO expects HxWx3 uint8 RGB')
    h, w = rgb.shape[:2]
    gain = min(size / w, size / h) * content_scale
    padding = ((size - w * gain) / 2, (size - h * gain) / 2)
    px, py = padding
    image = Image.fromarray(rgb).transform(
        (size, size), Image.Transform.AFFINE,
        (1 / gain, 0, -px / gain, 0, 1 / gain, -py / gain),
        Image.Resampling.BILINEAR, fillcolor=(114, 114, 114))
    tensor = np.ascontiguousarray(
        np.asarray(image).transpose(2, 0, 1)[None], dtype=np.float32) / 255
    return tensor, gain, padding


def _area(poly):
    if len(poly) < 3:
        return 0.
    p = np.asarray(poly)
    return abs(float(np.dot(p[:, 0], np.roll(p[:, 1], -1)) -
                     np.dot(p[:, 1], np.roll(p[:, 0], -1)))) * .5


def rotated_iou(a, b):
    # Sutherland-Hodgman convex clipping. corners() has positive signed area
    # in image coordinates; the interior is to the left of each clip edge.
    polygon = list(a.corners())
    clip = b.corners()
    for edge in range(4):
        start, end = clip[edge], clip[(edge + 1) % 4]
        direction = end - start
        def signed(p):
            d = p - start
            return direction[0] * d[1] - direction[1] * d[0]
        source, polygon = polygon, []
        if not source:
            break
        prev, ds = source[-1], signed(source[-1])
        for point in source:
            de = signed(point)
            if (de >= 0) != (ds >= 0):
                polygon.append(prev + (point - prev) * ds / (ds - de))
            if de >= 0:
                polygon.append(point)
            prev, ds = point, de
    intersection = _area(polygon)
    union = a.w * a.h + b.w * b.h - intersection
    return intersection / union if union > 0 else 0.


def decode(raw, image_shape, size=640, confidence=.25, iou=.45):
    raw = np.asarray(raw)
    if raw.ndim != 3 or raw.shape[0] != 1 or raw.shape[1] != 9:
        raise ValueError(f'Expected four-class raw OBB output [1,9,N], got {raw.shape}')
    p = raw[0].T
    classes = np.argmax(p[:, 4:8], axis=1)
    scores = p[np.arange(len(p)), 4 + classes]
    valid = np.isfinite(p).all(axis=1) & (scores >= confidence) & (p[:, 2] > 0) & (p[:, 3] > 0)
    indices = np.flatnonzero(valid)
    indices = indices[np.argsort(-scores[indices], kind='stable')]
    h, w = image_shape
    gain = min(size / w, size / h)
    padx, pady = (size - w * gain) / 2, (size - h * gain) / 2
    kept = []
    # Confidence filtering happens before geometry/NMS, like the ROS node.
    for idx in indices:
        row = p[idx]
        box = OBB(float(np.clip((row[0] - padx) / gain, 0, w)),
                  float(np.clip((row[1] - pady) / gain, 0, h)),
                  float(row[2] / gain), float(row[3] / gain), float(row[8]),
                  float(scores[idx]), int(classes[idx]))
        if all(box.class_id != old.class_id or rotated_iou(box, old) <= iou for old in kept):
            kept.append(box)
        if len(kept) >= 100:
            break
    return kept


def decode_content(raw, image_shape, gain, padding, size=640,
                   confidence=.25, iou=.45):
    """Remove padding predictions before NMS, then recover original pixels.

    Content-centered boxes may cross image edges: preserve their sizes, angles
    and corners so the geometry still samples the original aligned depth.
    """
    raw = np.asarray(raw)
    if raw.ndim != 3 or raw.shape[0] != 1 or raw.shape[1] != 9:
        return decode(raw, image_shape, size, confidence, iou)
    h, w = image_shape
    px, py = padding
    keep = ((raw[0, 0] >= px) & (raw[0, 0] < px + w * gain)
            & (raw[0, 1] >= py) & (raw[0, 1] < py + h * gain))
    boxes = decode(raw[:, :, keep], (size, size), size, confidence, iou)
    return [OBB((b.cx - px) / gain, (b.cy - py) / gain,
                b.w / gain, b.h / gain, b.angle, b.confidence, b.class_id)
            for b in boxes]


class YoloOBBDetector:
    def __init__(self, model_path=DEFAULT_MODEL, confidence=.25, iou=.45):
        import onnxruntime as ort
        self.model_path = Path(model_path).expanduser().resolve()
        if not self.model_path.is_file():
            raise FileNotFoundError(f'YOLO model missing: {self.model_path}; specify --yolo-model with a four-class OBB ONNX export')
        if not (0 < confidence <= 1 and 0 < iou <= 1):
            raise ValueError('YOLO confidence and IoU must be in (0,1]')
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 2
        opts.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(self.model_path), opts, providers=['CPUExecutionProvider'])
        inputs, outputs = self.session.get_inputs(), self.session.get_outputs()
        if len(inputs) != 1 or inputs[0].shape != [1, 3, 640, 640] or inputs[0].type != 'tensor(float)':
            raise ValueError('YOLO requires a float32 static [1,3,640,640] ONNX input')
        if len(outputs) != 1 or len(outputs[0].shape) != 3 or outputs[0].shape[:2] != [1, 9]:
            raise ValueError('YOLO requires raw OBB [1,9,N] output (export nms=False)')
        metadata = self.session.get_modelmeta().custom_metadata_map
        try:
            names = ast.literal_eval(metadata.get('names', '{}'))
        except (ValueError, SyntaxError) as exc:
            raise ValueError('Invalid YOLO class metadata') from exc
        if names != dict(enumerate(CLASS_NAMES)) or metadata.get('task') != 'obb':
            raise ValueError(f'YOLO must be task=obb with classes {CLASS_NAMES}; got {metadata.get("task")}, {names}')
        self.input_name = inputs[0].name
        self.confidence, self.iou = float(confidence), float(iou)

    def predict(self, rgb):
        tensor, gain, padding = prepare_input(rgb)
        output = self.session.run(None, {self.input_name: tensor})[0]
        return decode_content(output, rgb.shape[:2], gain, padding,
                              640, self.confidence, self.iou)


def add_yolo_arguments(parser):
    import os
    parser.add_argument('--debug-known-boxes', action='store_true',
                        help='temporary box truth/class/zone debug; measured depth calibration and estimated navigation retained')
    parser.add_argument('--yolo-model', default=os.environ.get('ROBOCON_YOLO_MODEL', str(DEFAULT_MODEL)),
                        help='four-class OBB ONNX model (default: exported obb7/best.pt)')
    parser.add_argument('--yolo-confidence', type=float, default=float(os.environ.get('ROBOCON_YOLO_CONFIDENCE', '.25')))
    parser.add_argument('--yolo-iou', type=float, default=float(os.environ.get('ROBOCON_YOLO_IOU', '.45')))
