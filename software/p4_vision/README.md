# RIVA P4 — Computer vision

Andrew Elkess ([@andrewymn](https://github.com/andrewymn)) developed P4 for RIVA Project I. It detects floating litter with a single-class YOLOX-S model, tracks detections, locks a target, and reports normalized horizontal error and alignment. It runs as a standalone Python module.

## Setup and smoke test

Run from this directory with Python 3.10 or later. The release checks ran on Python 3.12.

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-vision.txt
.venv/bin/python -m unittest discover -s tests
.venv/bin/python -m riva_vision.mock_demo
```

The mock uses synthetic boxes. To run real detections on recorded video, supply an authorized copy of the verified ONNX export. Place the model and [deployment configuration](results/deployment.json) together. The program checks the model hash against that configuration.

```sh
mkdir -p models/riva_yolox_s
cp results/deployment.json models/riva_yolox_s/deployment.json
.venv/bin/python -m riva_vision.demo \
  --deployment models/riva_yolox_s/deployment.json \
  --source /path/to/recorded-video.mp4 \
  --output runs/vision/annotated.mp4 --log runs/vision/detections.jsonl
```

Use fresh output paths. With an unpacked local copy of the team's P6 delivery, run the integration tests and example pond replay.

```sh
RIVA_P6_PATH=/path/to/P6-Mission .venv/bin/python -m unittest discover -s tests
.venv/bin/python -m integration.run_p6_replay pond \
  --p6 /path/to/P6-Mission --out runs/pond
```

The pond is a closed-loop software simulation with boxes computed from the simulated scene. Video and test-photo replays use recorded inputs. Real model predictions can drive the simulated control stack, but the simulated boat cannot change the recorded scene. Replays may script the intake-ready signal. The external P6 adapter rejects frames older than 300 ms and applies its own 0.50 confidence gate.

## Integration interface

The target contains validity, track ID, class, confidence, bounding box in pixels, normalized horizontal error, alignment, frame size and index, status, capture timestamp and stream ID. The horizontal error is `(center_x - width / 2) / (width / 2)`, with negative values on image-left. The default alignment window is ±0.10. Status progresses through `new`, `tracking`, `reacquired`, `held`, `lost` and `none`. The hold defaults to three frames. Invalid targets expose no ID, box or error.

Live capture timestamps use the host monotonic clock immediately after frame read. File replay timestamps use media position plus the optional start offset. Capture timestamp and stream ID are null if the caller omits them. P6 maps capture time to its source timestamp.

## Training, export and evaluation

The [Colab notebook](colab/train_yolox_fml.ipynb) and [dataset and training record](docs/DATASET_AND_TRAINING.md) document the workflow. The preserved notebook defaults to the earlier set-based split. The reported model used `DATASET = "fml_by_date"`. To regenerate the paired notebook and local input ZIP, download the FML publisher's SHA256SUMS file and run `python3 colab/build_notebook.py /path/to/SHA256SUMS`. Upload the generated ZIP with its matching notebook. The approval flags are off by default.

The local exporter needs PyTorch, ONNX and the pinned YOLOX checkout on `PYTHONPATH`. The evaluator also needs `pycocotools`. Use an authorized checkpoint and the FML V2 `single_sets` directory.

```sh
.venv/bin/python -m pip install torch onnx pycocotools
mkdir -p runs/reproduction
PYTHONPATH=/path/to/YOLOX .venv/bin/python scripts/export_local.py \
  --checkpoint /path/to/best_ckpt.pth --onnx runs/reproduction/model.onnx \
  --data /path/to/single_sets --report runs/reproduction/parity.json
.venv/bin/python scripts/evaluate_local.py val \
  --onnx runs/reproduction/model.onnx --data /path/to/single_sets --out runs/reproduction
.venv/bin/python scripts/evaluate_local.py test \
  --onnx runs/reproduction/model.onnx --data /path/to/single_sets --out runs/reproduction
```

Validation selects and freezes operating thresholds before the test run. The test script refuses to reuse an existing test report path.

## Verified Project I results

FML V2 contained 5,299 images and 16,457 boxes. The splits by recording date contained 2,731 training, 1,995 validation, and 573 test images. Training ran for 40 epochs. Epoch 30 was the best validated checkpoint among 16 evaluated epochs.

| Test measure | Result |
| --- | ---: |
| COCO mAP@50 | 88.13% |
| COCO mAP@50:95 | 53.80% |
| Precision at IoU 0.50 | 90.45% |
| Recall at IoU 0.50 | 83.21% |
| Median CPU inference on Apple M2 | 82.8 ms |

Precision and recall use confidence 0.15 and NMS 0.45, selected from 54 validation settings. COCO AP uses its separate scoring configuration of confidence 0.001 and NMS 0.65. The M2 latency figure is from 200 validation frames with OpenCV DNN on CPU. A later replay exceeded a 300 ms frame budget on 2 of 250 frames, and P6 rejected the stale frames. See the [test report](results/test/test_report.json), [latency report](results/latency/report.json), [training curves](results/curves_and_metrics/training_curves.png), and [annotated test examples](results/test/examples_random_test_images.jpg).

The team retained 314 suspected empty-label images unchanged during training and evaluation. The number of FML sites was unverified, and a similarity audit found visually related images across the date-based splits. Cross-dataset evidence is limited to a short TUD-GV replay. The nearest-centroid tracker can swap identities when objects pass near one another and can lose tracks during fast camera motion. Raspberry Pi benchmarking, live camera integration, and physical water testing remain Project II work.

## Attribution

- The tracker is adapted from Andrew Elkess's earlier VisionGuard_AI project with his permission.
- YOLOX source is Apache-2.0 at pinned commit `6ddff4824372906469a7fae2dc3206c7aa4bbaee`. The OpenCV DNN adapter follows OpenCV Zoo's Apache-2.0 YOLOX example at `a74cdfad`. See the [YOLOX source license](https://github.com/Megvii-BaseDetection/YOLOX/blob/6ddff4824372906469a7fae2dc3206c7aa4bbaee/LICENSE) and the [OpenCV Zoo license](docs/LICENSE-OpenCV-Zoo.txt). The pretrained checkpoint's separate redistribution terms remain unconfirmed.
- Floating Marine Litter V2 by Guido Lazzerini, Fausto Ferreira, and Alessandro Ridolfi, SEANOE, [DOI 10.17882/106148](https://doi.org/10.17882/106148), under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The test montage resizes and crops dataset images and overlays ground-truth boxes and model predictions.
- TUD-GV object-detection dataset by Tianlong Jia, Andre Jehan Vallendar, Rinze de Vries, Zoran Kapelan, and Riccardo Taormina, [Zenodo DOI 10.5281/zenodo.13730228](https://doi.org/10.5281/zenodo.13730228), under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). See the [associated paper](https://doi.org/10.1016/j.watres.2024.122405).
