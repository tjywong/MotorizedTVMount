"""Finds people with YOLOv8n-pose and works out where each one's centre of mass is.

The model gives each person a box and 17 body points (nose, eyes, ears, shoulders,
elbows, wrists, hips, knees, ankles), each with a confidence. The centre of mass is
taken from the torso: a point just above the middle of the hips, where a standing
person's centre of mass sits. Unlike the middle of the box, it doesn't jump when
someone raises an arm or a leg goes out of the picture.

The model runs with ONNX Runtime when it's installed, otherwise with OpenCV's own DNN
module if the board's OpenCV has one (MotorMount's doesn't). Pre- and post-processing
are plain NumPy, so only the fallback needs cv2.dnn.
"""
from __future__ import annotations

import os
import re
from dataclasses import dataclass

import cv2
import numpy as np

L_SHOULDER, R_SHOULDER, L_HIP, R_HIP = 5, 6, 11, 12
NMS_IOU = 0.45
HIP_WEIGHT = 0.8   # centre of mass = 80% of the way from the shoulders' middle to the hips' middle


@dataclass
class Person:
    box: tuple[float, float, float, float]   # x1, y1, x2, y2 in frame pixels
    score: float
    keypoints: np.ndarray                    # (17, 3): x, y, confidence
    com: tuple[float, float]                 # centre of mass, frame pixels

    @property
    def area(self) -> float:
        return (self.box[2] - self.box[0]) * (self.box[3] - self.box[1])


def centre_of_mass(kpts: np.ndarray, box, keypoint_conf: float) -> tuple[float, float]:
    """From the shoulders and hips that are visible; the middle of the box if none are."""
    seen = lambda idx: [kpts[i, :2] for i in idx if kpts[i, 2] > keypoint_conf]   # noqa: E731
    shoulders, hips = seen((L_SHOULDER, R_SHOULDER)), seen((L_HIP, R_HIP))
    x1, y1, x2, y2 = box
    if shoulders and hips:
        s, h = np.mean(shoulders, axis=0), np.mean(hips, axis=0)
        c = s + HIP_WEIGHT * (h - s)
    elif hips:
        c = np.mean(hips, axis=0)
    elif shoulders:   # sitting behind something: hips hidden, so guess they're below the shoulders
        s = np.mean(shoulders, axis=0)
        c = (s[0], min(s[1] + 0.25 * (y2 - y1), y2))
    else:
        c = ((x1 + x2) / 2, (y1 + y2) / 2)
    return float(c[0]), float(c[1])


def nms(boxes: np.ndarray, scores: np.ndarray, iou_max: float) -> list[int]:
    """Greedy non-maximum suppression on (x1, y1, x2, y2) boxes: indices kept, best first."""
    area = (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1])
    order, keep = np.argsort(-scores), []
    while len(order):
        i, rest = order[0], order[1:]
        keep.append(int(i))
        w = np.clip(np.minimum(boxes[i, 2], boxes[rest, 2]) - np.maximum(boxes[i, 0], boxes[rest, 0]), 0, None)
        h = np.clip(np.minimum(boxes[i, 3], boxes[rest, 3]) - np.maximum(boxes[i, 1], boxes[rest, 1]), 0, None)
        inter = w * h
        order = rest[inter / (area[i] + area[rest] - inter + 1e-9) <= iou_max]
    return keep


class BodyDetector:
    def __init__(self, model_path: str, threads: int, person_conf: float, keypoint_conf: float):
        size = re.search(r"(\d+)x(\d+)", os.path.basename(model_path))
        if not size:
            raise ValueError(f"{model_path}: the input size (like 224x384) must be in the file name")
        self.in_h, self.in_w = int(size.group(1)), int(size.group(2))
        self.person_conf, self.keypoint_conf = person_conf, keypoint_conf
        self.session = self.net = None
        try:
            import onnxruntime as ort
            opts = ort.SessionOptions()
            opts.intra_op_num_threads = threads
            opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
            self.session = ort.InferenceSession(model_path, opts, providers=["CPUExecutionProvider"])
            self.input_name = self.session.get_inputs()[0].name
            self.backend = "onnxruntime"
        except Exception as e:   # not installed, or wouldn't load: OpenCV can run the same model
            print(f"[INFO] ONNX Runtime unavailable ({e}); using OpenCV DNN")
            if not hasattr(cv2, "dnn"):
                raise RuntimeError("no way to run the model: ONNX Runtime won't load "
                                   f"({e}) and this OpenCV has no DNN module") from e
            cv2.setNumThreads(threads)
            self.net = cv2.dnn.readNetFromONNX(model_path)
            self.backend = "opencv"

    def _run(self, blob: np.ndarray) -> np.ndarray:
        if self.session is not None:
            return self.session.run(None, {self.input_name: blob})[0]
        self.net.setInput(blob)
        return self.net.forward()

    def detect(self, frame: np.ndarray) -> list[Person]:
        h, w = frame.shape[:2]
        scale = min(self.in_w / w, self.in_h / h)
        if scale != 1:
            frame = cv2.resize(frame, (round(w * scale), round(h * scale)), interpolation=cv2.INTER_AREA)
        # Pad at the bottom/right so model coordinates are just frame coordinates * scale
        canvas = np.full((self.in_h, self.in_w, 3), 114, np.uint8)
        canvas[:frame.shape[0], :frame.shape[1]] = frame
        # BGR HWC uint8 -> RGB NCHW float 0..1
        blob = np.ascontiguousarray(canvas[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32) / 255.0

        # Each row: box cx, cy, w, h, person score, then 17 keypoints of (x, y, confidence)
        preds = self._run(blob)[0].T
        preds = preds[preds[:, 4] > self.person_conf]
        if len(preds) == 0:
            return []
        boxes = np.column_stack((preds[:, 0] - preds[:, 2] / 2, preds[:, 1] - preds[:, 3] / 2,
                                 preds[:, 0] + preds[:, 2] / 2, preds[:, 1] + preds[:, 3] / 2))

        people = []
        for i in nms(boxes, preds[:, 4], NMS_IOU):
            cx, cy, bw, bh = preds[i, :4] / scale
            box = (float(cx - bw / 2), float(cy - bh / 2), float(cx + bw / 2), float(cy + bh / 2))
            kpts = preds[i, 5:].reshape(17, 3).copy()
            kpts[:, :2] /= scale
            people.append(Person(box, float(preds[i, 4]), kpts, centre_of_mass(kpts, box, self.keypoint_conf)))
        return people
