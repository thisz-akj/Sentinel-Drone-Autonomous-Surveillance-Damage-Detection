# Rust segmentation and live confirmation

## Data and training

The [Corrosion in Industrial Complexes in Ostrava dataset](https://doi.org/10.5281/zenodo.11235637)
by Matej Frič is distributed under CC BY 4.0. It provides 105 image/mask
pairs with official splits of 75 training, 15 validation, and 15 test
images. The project uses those splits unchanged. The training code uses
random crops, horizontal flips, brightness and contrast adjustments, and
occasional mild blur. Dataset images and masks are not included here.

```bash
mkdir -p external/corrosion-data
curl -fL 'https://zenodo.org/records/11235637/files/corrosion-in-industrial-complexes-in-ostrava.zip?download=1' \
  -o external/corrosion-data/ostrava.zip
unzip -d external/corrosion-data external/corrosion-data/ostrava.zip
.venv/bin/python -m pip install 'torch==2.5.1' --index-url https://download.pytorch.org/whl/cpu
.venv/bin/python -m pip install 'opencv-python-headless==4.11.0.86' 'onnx==1.17.0'
.venv/bin/python scripts/train_rust_model.py \
  external/corrosion-data/corrosion-in-industrial-complexes-in-ostrava --epochs 24 --threads 4
```

The two-level U-Net is trained on CPU with binary cross-entropy plus Dice
loss. Checkpoint and probability threshold selection use validation IoU.
The selected checkpoint is epoch 9 with a probability threshold of 0.60
and validation IoU of 0.799. The exporter compares probabilities from
PyTorch and OpenCV ONNX inference. The live worker loads
`models/rust-segmentation/rust.onnx` with the system OpenCV; PyTorch is a
training dependency.

### Improved transfer-learning model

The second model uses the ImageNet-pretrained torchvision ResNet-18 encoder
through layer 3 and a U-Net-style decoder. The stem and first residual stage
are frozen. The remaining encoder stages use a lower learning rate than
the decoder, and the encoder batch-normalization statistics stay frozen.
Training uses background-rich crops and a Tversky overlap term that
penalizes false-positive pixels more heavily. The checkpoint and threshold
were selected solely on the same 15-image validation split.

```bash
.venv/bin/python -m pip install 'torchvision==0.20.1' --index-url https://download.pytorch.org/whl/cpu
TORCH_HOME="$PWD/external/torch-cache" .venv/bin/python scripts/train_rust_model.py \
  external/corrosion-data/corrosion-in-industrial-complexes-in-ostrava \
  --architecture resnet18 --epochs 28 --threads 6
```

The best validation checkpoint was epoch 18 with IoU 0.853 and a 0.50
probability threshold. The new ONNX model has 3.06 million parameters and
is approximately 12 MiB. PyTorch and OpenCV inference passed the export
parity check.

## Held-out benchmark

| Method | Rust IoU | Precision | Recall | F1 |
| --- | ---: | ---: | ---: | ---: |
| Fixed HSV threshold | 0.473 | 0.523 | 0.833 | 0.643 |
| Compact U-Net, ONNX | 0.509 | 0.532 | 0.924 | 0.675 |
| ResNet-18 U-Net, ONNX | 0.779 | 0.852 | 0.902 | 0.876 |

Both methods use the same 15 test images and nearest-neighbor resized
masks at 224 × 224. Counts are pooled before computing metrics. Latency
was measured with one OpenCV thread after a warm-up. These scores cover
rust segmentation on one dataset and do not establish field accuracy,
full-panel coverage, corrosion depth, or safe deployment.

The transfer model increased median standalone CPU inference from
18.4 ms to 32.1 ms. The test-set 95th percentile was 36.1 ms for the
transfer model. The larger model reduced false-positive area on this
test set, with a small decrease in recall.

Mean per-image IoU improved from 0.687 to 0.756, with gains on 7 of 15
images. The larger pooled-pixel improvement therefore reflects uneven
gains across this small split.

## Flight integration

The inspection controller anchors PX4 local NED to the surveyed pad
at launch. It transforms local position, aircraft attitude, and the
camera mount into a timestamped ENU camera pose. The camera worker
projects the mapped panel, analyzes its interior, and sends observations
to the controller over loopback. After temporal agreement on a candidate,
the drone moves 23 cm toward the panel for a confirmation burst, then
rejoins the inspection route.

The warehouse simulation exercises a domain shift. The CNN recognized
the weathered painted panel but missed the subtler rust-spotted panel on
recorded development frames. The color fallback remains visible and
separately labeled in the report. The first integrated flight also
showed that using the whole projected panel could leak adjacent pixels
onto the clean panel. The current inset limits evaluation to the central
region to tolerate this pose error. It trades away coverage near the edges.
The exported mask on panel 03 also includes part of the red painted stripe,
which illustrates the need for inspector review and better negative examples.

In a model-only replay of the same 71 surveyed warehouse frames, both
models flagged the weathered panel in 24 of 24 frames and the clean panel
in 0 of 23. Neither passed the area gate on the subtle rust-spotted panel
in 24 frames. The transfer model produced a median 0.67% mask there,
below the 2% gate. Keep the separately labeled color fallback for this
setting. This replay uses panel-level observations and has no simulator
pixel masks.

```bash
/usr/bin/python3 scripts/compare_sim_rust_models.py logs/ml-warehouse-pass-02 \
  models/rust-segmentation models/rust-resnet18
INSPECTION_ML=1 INSPECTION_MODEL_DIR=models/rust-resnet18 bash scripts/launch_x500.sh inspection
```

## Verified live mission

The final test completed all three survey stops and two closer confirmation
stops. The clean panel remained unflagged. The color check raised the
rust-spotted panel and the trained model raised the weathered painted
panel. The estimated locations of the two evidence pixels were 5.7 cm and
3.9 cm from the corresponding projections using Gazebo ground truth.
This compares camera localization for those two pixels. It is not a
measurement of accuracy against independently surveyed rust boundaries.

PX4 reported touchdown and disarming after 53.55 simulated seconds
airborne, with no failsafe recorded. Gazebo measured a 2.75 cm horizontal
touchdown error. See the [structured findings](../examples/warehouse-inspection/ml_findings.json)
and [landing measurements](../examples/warehouse-inspection/landing-score.json).
The full local data are in `logs/ml-warehouse-pass-02/`.

## ResNet-18 live verification

The higher-accuracy model completed the survey and both confirmation stops
in Gazebo. Its report kept the clean panel unflagged, attributed the spotty
rust finding to the color fallback, and attributed the weathered panel
finding to the trained model. The latter mask still includes some painted
pixels. The vehicle touched down 5.94 cm from the pad center and disarmed
without a failsafe. Its [review report](../examples/warehouse-resnet18/inspection-report.html)
and [structured evidence](../examples/warehouse-resnet18/ml_findings.json)
are available. Raw telemetry and frames are in
`logs/resnet18-warehouse-pass/`.
