"""OpenCV inference for the exported corrosion segmentation model."""

import json
from pathlib import Path

import cv2
import numpy as np


DEFAULT_MODEL = Path(__file__).resolve().parents[1] / "models/rust-segmentation"


def inspection_model(scene):
    path = scene.get("segmentation_model_dir")
    folder = Path(__file__).resolve().parents[1] / path if path else DEFAULT_MODEL
    return RustModel(folder)


def color_baseline(image):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (3, 75, 20), (29, 255, 220))
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0


class RustModel:
    def __init__(self, folder=DEFAULT_MODEL):
        self.metadata = json.loads((folder / "model.json").read_text())
        self.size = int(self.metadata["input_size"])
        self.threshold = float(self.metadata["threshold"])
        self.network = cv2.dnn.readNetFromONNX(str(folder / "rust.onnx"))

    def probabilities(self, image):
        blob = cv2.dnn.blobFromImage(image, 1 / 255, (self.size, self.size), swapRB=True)
        self.network.setInput(blob)
        logits = self.network.forward()[0, 0]
        probability = 1 / (1 + np.exp(-np.clip(logits, -30, 30)))
        return cv2.resize(probability, (image.shape[1], image.shape[0]), interpolation=cv2.INTER_LINEAR)

    def mask(self, image):
        return self.probabilities(image) >= self.threshold
