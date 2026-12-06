#!/usr/bin/env python3
"""Train a compact rust segmentation network on the fixed Ostrava splits."""

import argparse
import copy
import json
from pathlib import Path
import time

import cv2
import numpy as np
import torch
from torch import nn
from torch.nn import functional as F
from torch.utils.data import DataLoader, Dataset

from rust_model import DEFAULT_MODEL, RustModel, color_baseline


SIZE = 224
SEED = 89
THRESHOLDS = (0.30, 0.35, 0.40, 0.45, 0.50, 0.55, 0.60, 0.65, 0.70)
TRANSFER_THRESHOLDS = (*THRESHOLDS, 0.75, 0.80, 0.85, 0.90)


def block(in_channels, out_channels):
    return nn.Sequential(
        nn.Conv2d(in_channels, out_channels, 3, padding=1, bias=False),
        nn.BatchNorm2d(out_channels), nn.ReLU(),
        nn.Conv2d(out_channels, out_channels, 3, padding=1, bias=False),
        nn.BatchNorm2d(out_channels), nn.ReLU(),
    )


class RustNet(nn.Module):
    """Two-level encoder/decoder with skip connections."""

    def __init__(self):
        super().__init__()
        self.first = block(3, 12)
        self.second = block(12, 24)
        self.bridge = block(24, 40)
        self.up_second = nn.ConvTranspose2d(40, 24, 2, stride=2)
        self.decode_second = block(48, 24)
        self.up_first = nn.ConvTranspose2d(24, 12, 2, stride=2)
        self.decode_first = block(24, 12)
        self.classifier = nn.Conv2d(12, 1, 1)

    def forward(self, image):
        first = self.first(image)
        second = self.second(F.max_pool2d(first, 2))
        middle = self.bridge(F.max_pool2d(second, 2))
        decoded = self.decode_second(torch.cat((self.up_second(middle), second), 1))
        decoded = self.decode_first(torch.cat((self.up_first(decoded), first), 1))
        return self.classifier(decoded)


class TransferRustNet(nn.Module):
    """ImageNet-pretrained ResNet stages with a compact U-Net decoder."""

    def __init__(self):
        super().__init__()
        from torchvision.models import ResNet18_Weights, resnet18

        backbone = resnet18(weights=ResNet18_Weights.IMAGENET1K_V1)
        self.stem = nn.Sequential(backbone.conv1, backbone.bn1, backbone.relu)
        self.low = backbone.layer1
        self.middle = backbone.layer2
        self.deep = backbone.layer3
        for layer in (self.stem, self.low):
            layer.requires_grad_(False)
        self.up_middle = nn.ConvTranspose2d(256, 64, 2, stride=2)
        self.decode_middle = block(192, 64)
        self.up_low = nn.ConvTranspose2d(64, 32, 2, stride=2)
        self.decode_low = block(96, 32)
        self.up_stem = nn.ConvTranspose2d(32, 16, 2, stride=2)
        self.decode_stem = block(80, 16)
        self.classifier = nn.ConvTranspose2d(16, 1, 2, stride=2)
        self.register_buffer("mean", torch.tensor([0.485, 0.456, 0.406]).view(1, 3, 1, 1))
        self.register_buffer("std", torch.tensor([0.229, 0.224, 0.225]).view(1, 3, 1, 1))

    def train(self, mode=True):
        super().train(mode)
        for layer in (self.stem, self.low, self.middle, self.deep):
            for module in layer.modules():
                if isinstance(module, nn.BatchNorm2d):
                    module.eval()
        return self

    def forward(self, rgb):
        stem = self.stem((rgb - self.mean) / self.std)
        low = self.low(F.max_pool2d(stem, 3, stride=2, padding=1))
        middle = self.middle(low)
        deep = self.deep(middle)
        decoded = self.decode_middle(torch.cat((self.up_middle(deep), middle), 1))
        decoded = self.decode_low(torch.cat((self.up_low(decoded), low), 1))
        decoded = self.decode_stem(torch.cat((self.up_stem(decoded), stem), 1))
        return self.classifier(decoded)

    def parameter_groups(self):
        encoder = list(self.middle.parameters()) + list(self.deep.parameters())
        encoder_ids = {id(parameter) for parameter in encoder}
        decoder = [parameter for parameter in self.parameters()
                   if parameter.requires_grad and id(parameter) not in encoder_ids]
        return [{"params": encoder, "lr": 0.00015}, {"params": decoder, "lr": 0.0015}]


def load_split(folder):
    masks = {p.stem: p for p in (folder / "masks").glob("*.png")}
    paths = sorted((folder / "images").glob("*.jpg"))
    if not paths or set(masks) != {p.stem for p in paths}:
        raise ValueError(f"Image/mask pairs missing or mismatched in {folder}")
    result = []
    for path in paths:
        image = cv2.imread(str(path), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
        mask = cv2.imread(str(masks[path.stem]), cv2.IMREAD_GRAYSCALE)
        if image is None or mask is None or image.shape[:2] != mask.shape:
            raise ValueError(f"Unreadable or mismatched image/mask: {path.name}")
        result.append((path.name, cv2.resize(image, (SIZE, SIZE), interpolation=cv2.INTER_AREA),
                       cv2.resize(mask, (SIZE, SIZE), interpolation=cv2.INTER_NEAREST) > 0))
    return result


def tensor(image):
    rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
    return torch.from_numpy(rgb.transpose(2, 0, 1).copy()).float().div_(255)


class Augmented(Dataset):
    def __init__(self, items, background_crops=False):
        self.items = items
        self.background_crops = background_crops

    def __len__(self):
        return len(self.items)

    def __getitem__(self, index):
        _, bgr, mask = self.items[index]
        if np.random.random() < 0.5:
            bgr, mask = bgr[:, ::-1], mask[:, ::-1]
        negative_crop = self.background_crops and np.random.random() < 0.25
        if negative_crop or np.random.random() < 0.6:
            side = np.random.randint(int(SIZE * (0.40 if negative_crop else 0.65)), SIZE)
            x, y = np.random.randint(0, SIZE - side + 1, size=2)
            if negative_crop:
                candidates = [(x, y), *np.random.randint(0, SIZE - side + 1, size=(7, 2))]
                x, y = min(candidates, key=lambda item: mask[
                    item[1]:item[1] + side, item[0]:item[0] + side].mean())
            bgr = cv2.resize(bgr[y:y + side, x:x + side], (SIZE, SIZE))
            mask = cv2.resize(mask[y:y + side, x:x + side].astype(np.uint8),
                              (SIZE, SIZE), interpolation=cv2.INTER_NEAREST) > 0
        image = tensor(bgr)
        image = torch.clamp(image * np.random.uniform(0.72, 1.28) +
                            np.random.uniform(-0.09, 0.09), 0, 1)
        if np.random.random() < 0.15:
            image = F.avg_pool2d(image[None], 3, stride=1, padding=1)[0]
        return image, torch.from_numpy(mask[None].copy()).float()


def counts(prediction, target):
    return np.array([np.count_nonzero(prediction & target),
                     np.count_nonzero(prediction & ~target),
                     np.count_nonzero(~prediction & target)], np.int64)


def metrics(total):
    tp, fp, fn = (int(value) for value in total)
    return {"iou": tp / max(1, tp + fp + fn), "precision": tp / max(1, tp + fp),
            "recall": tp / max(1, tp + fn), "f1": 2 * tp / max(1, 2 * tp + fp + fn)}


@torch.inference_mode()
def validate(model, samples, thresholds):
    model.eval()
    totals = np.zeros((len(thresholds), 3), dtype=np.int64)
    for _, image, mask in samples:
        probability = model(tensor(image)[None]).sigmoid()[0, 0].numpy()
        for index, threshold in enumerate(thresholds):
            totals[index] += counts(probability >= threshold, mask)
    scores = [metrics(total)["iou"] for total in totals]
    best = int(np.argmax(scores))
    return scores[best], thresholds[best]


def evaluate(model, samples, output):
    totals = np.zeros((2, 3), dtype=np.int64)
    times, results = [], []
    model.probabilities(samples[0][1])
    for name, image, mask in samples:
        start = time.perf_counter()
        prediction = model.mask(image)
        times.append((time.perf_counter() - start) * 1000)
        baseline = color_baseline(image)
        current = [counts(prediction, mask), counts(baseline, mask)]
        totals += current
        results.append({"image": name, "ml_iou": metrics(current[0])["iou"],
                        "color_iou": metrics(current[1])["iou"]})
    (output / "per_image.json").write_text(json.dumps(results, indent=2) + "\n")
    return {"ml": metrics(totals[0]), "color": metrics(totals[1]),
            "cpu_ms_median": float(np.median(times)),
            "cpu_ms_p95": float(np.percentile(times, 95))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("--epochs", type=int, default=24)
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--architecture", choices=("compact", "resnet18"), default="compact")
    parser.add_argument("--model", type=Path)
    parser.add_argument("--results", type=Path)
    args = parser.parse_args()
    transfer = args.architecture == "resnet18"
    args.model = args.model or (DEFAULT_MODEL.with_name("rust-resnet18") if transfer else DEFAULT_MODEL)
    args.results = args.results or Path("logs/rust-resnet18-benchmark" if transfer else "logs/rust-benchmark")
    torch.manual_seed(SEED)
    np.random.seed(SEED)
    torch.set_num_threads(args.threads)
    cv2.setNumThreads(1)
    training = load_split(args.dataset / "train")
    validation = load_split(args.dataset / "validation")
    test = load_split(args.dataset / "test")
    batches = DataLoader(Augmented(training, background_crops=transfer), batch_size=8, shuffle=True)
    model = TransferRustNet() if transfer else RustNet()
    parameters = model.parameter_groups() if transfer else model.parameters()
    optimizer = torch.optim.AdamW(parameters, lr=0.003)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=args.epochs)
    best = -1
    history = []
    for epoch in range(args.epochs):
        model.train()
        losses = []
        for image, target in batches:
            optimizer.zero_grad()
            logits = model(image)
            probability = logits.sigmoid()
            true_positive = (probability * target).sum()
            false_positive = (probability * (1 - target)).sum()
            false_negative = ((1 - probability) * target).sum()
            weight = 0.60 if transfer else 0.50
            overlap = ((true_positive + 0.5) /
                       (true_positive + weight * false_positive + (1 - weight) * false_negative + 0.5))
            loss = F.binary_cross_entropy_with_logits(logits, target) + 1 - overlap
            loss.backward()
            optimizer.step()
            losses.append(float(loss.detach()))
        schedule.step()
        score, threshold = validate(model, validation, TRANSFER_THRESHOLDS if transfer else THRESHOLDS)
        record = {"epoch": epoch + 1, "loss": float(np.mean(losses)),
                  "validation_iou": score, "threshold": threshold}
        history.append(record)
        print(json.dumps(record), flush=True)
        if score > best:
            best, checkpoint, selection = score, copy.deepcopy(model.state_dict()), record

    args.model.mkdir(parents=True, exist_ok=True)
    args.results.mkdir(parents=True, exist_ok=True)
    model.load_state_dict(checkpoint)
    model.eval()
    torch.onnx.export(model, torch.zeros(1, 3, SIZE, SIZE), str(args.model / "rust.onnx"),
                      input_names=["image"], output_names=["rust_logits"], opset_version=12)
    metadata = {"architecture": "resnet18_u_net" if transfer else "compact_u_net", "input_size": SIZE,
                "threshold": selection["threshold"], "selected_epoch": selection["epoch"],
                "parameters": sum(p.numel() for p in model.parameters()),
                "training_data": "https://doi.org/10.5281/zenodo.11235637"}
    if transfer:
        metadata["pretraining"] = "torchvision ResNet18 ImageNet1K V1, stages through layer3"
    (args.model / "model.json").write_text(json.dumps(metadata, indent=2) + "\n")
    exported = RustModel(args.model)
    check_image = validation[0][1]
    with torch.inference_mode():
        expected = model(tensor(check_image)[None]).sigmoid()[0, 0].numpy()
    if np.max(np.abs(exported.probabilities(check_image) - expected)) > 0.001:
        raise RuntimeError("Exported ONNX probabilities differ from PyTorch")
    benchmark = {"samples": {"train": len(training), "validation": len(validation), "test": len(test)},
                 "seed": SEED, "selection": selection,
                 "test": evaluate(exported, test, args.results), "history": history}
    (args.results / "benchmark.json").write_text(json.dumps(benchmark, indent=2) + "\n")
    print(json.dumps(benchmark["test"], indent=2), flush=True)


if __name__ == "__main__":
    main()
