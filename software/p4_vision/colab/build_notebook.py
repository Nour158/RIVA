"""Build colab_inputs.zip and train_yolox_fml.ipynb together. Edit cells here, then rerun.

Needs both split proposals in ../splits and the publisher's SHA256SUMS file as its argument.
"""
import csv
import json
import sys
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
from riva_colab import PARTS, digest  # noqa: E402

if len(sys.argv) != 2:
    raise SystemExit("Usage: python colab/build_notebook.py /path/to/SHA256SUMS")
FML_SUMS = Path(sys.argv[1])
FML_SIZE = 4517292292
YOLOX_COMMIT = "6ddff4824372906469a7fae2dc3206c7aa4bbaee"
WEIGHTS_SHA = "f55ded7181e1b0c13285c56e7790b8f0e8f8db590fe4edb37f0b7f345c913a30"


def build_inputs():
    files = {"riva_colab.py": HERE / "riva_colab.py", "fetch_ranges.py": ROOT / "scripts/fetch_ranges.py"}
    for name in ("__init__.py", "tracker.py", "yolox_detector.py"):
        files[f"riva_vision/{name}"] = ROOT / "riva_vision" / name
    datasets = {}
    for dataset in ("tudgv", "fml", "fml_by_date"):
        counts = {}
        for part in PARTS:
            path = ROOT / "splits" / dataset / f"{part}.csv"
            files[f"{dataset}/{part}.csv"] = path
            with path.open(newline="") as f:
                rows = list(csv.DictReader(f))
            counts[part] = {"images": len(rows), "boxes": sum(int(r["boxes"]) for r in rows)}
        files[f"{dataset}/summary.json"] = ROOT / "splits" / dataset / "summary.json"
        datasets[dataset] = counts
    manifest = {"files": {n: digest(p) for n, p in files.items()}, "datasets": datasets}
    out = HERE / "colab_inputs.zip"
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
        for name, path in files.items():
            z.write(path, name)
        z.writestr("MANIFEST.json", json.dumps(manifest, indent=2))
    return out, datasets


inputs_zip, datasets = build_inputs()
fml_sha = FML_SUMS.read_text().split()[0]
assert len(fml_sha) == 64

cells = []


def md(text):
    cells.append({"cell_type": "markdown", "metadata": {}, "source": text.strip().splitlines(True)})


def code(text):
    for key, value in (("@ZIP_SHA@", digest(inputs_zip)), ("@FML_SHA@", fml_sha), ("@FML_SIZE@", str(FML_SIZE)),
                       ("@COMMIT@", YOLOX_COMMIT), ("@WEIGHTS_SHA@", WEIGHTS_SHA)):
        text = text.replace(key, value)
    cells.append({"cell_type": "code", "metadata": {}, "execution_count": None, "outputs": [],
                  "source": text.strip().splitlines(True)})


md("""
# RIVA P4: YOLOX-S on Colab (FML, TUD-GV fallback)
**This notebook has not been run on Colab.** Prepared for the reported runtime: Tesla T4 (15 GB),
Python 3.13, PyTorch 2.14.1+cu130, about 120 GB free. Select a GPU runtime, upload `colab_inputs.zip` when asked, run top to bottom.

Order: setup and integrity checks > smoke test > (review) > full training > (freeze) > one test-set evaluation.
Every approval flag below is `False`. Set each only after the matching review.
""")

code("""
AUDIT_APPROVED   = False  # FML audit reviewed
SPLIT_APPROVED   = False  # group-based split reviewed
LICENSE_APPROVED = False  # team confirms authorized use of the checkpoint and accepts the YOLOX source and data terms
SMOKE_APPROVED   = False  # allow the few-minute GPU smoke test
RUN_FINAL_TEST   = False  # only after the model and thresholds are frozen

DATASET = "fml"           # "fml" (by set), "fml_by_date" (stricter), or "tudgv" (fallback)
EPOCHS, BATCH, SMOKE_BATCH, SIZE, SEED = 40, 16, 8, 640, 27
SAVE_TO_DRIVE = True      # required for full training: checkpoints must survive a disconnect
""")

code("""
!nvidia-smi
import shutil, subprocess, sys
from importlib.metadata import distributions
# The adapter and scripts were tested on OpenCV 4.x. Replace a 5.x install before cv2 is imported.
opencv = {d.metadata["Name"]: d.version for d in distributions() if d.metadata["Name"].startswith("opencv")}
print(opencv)
if any(v.startswith("5") for v in opencv.values()):
    assert "cv2" not in sys.modules, "Restart the runtime, then run this cell first"
    subprocess.run([sys.executable, "-m", "pip", "install", "-q", *[f"{n}>=4.8,<5" for n in opencv]], check=True)
import torch, cv2
assert torch.cuda.is_available(), "Select a GPU runtime"
assert cv2.__version__.startswith("4."), cv2.__version__
assert shutil.disk_usage("/content").free > 20e9, "Need 20 GB free"
gpu = torch.cuda.get_device_properties(0)
print(sys.version, torch.__version__, "CUDA build", torch.version.cuda, cv2.__version__)
print(gpu.name, round(gpu.total_memory / 1e9, 1), "GB GPU,", round(shutil.disk_usage("/content").free / 1e9), "GB disk free")

if SAVE_TO_DRIVE:
    from google.colab import drive
    drive.mount("/content/drive")
OUT = "/content/drive/MyDrive/riva_p4_runs" if SAVE_TO_DRIVE else "/content/runs"
!mkdir -p "$OUT"
""")

md("## Inputs: fail fast if anything differs from what was reviewed")

code("""
from google.colab import files
import hashlib, pathlib, zipfile
if not pathlib.Path("colab_inputs.zip").exists():
    files.upload()
got = hashlib.sha256(pathlib.Path("colab_inputs.zip").read_bytes()).hexdigest()
assert got == "@ZIP_SHA@", f"colab_inputs.zip does not match this notebook: {got}"
zipfile.ZipFile("colab_inputs.zip").extractall("/content/inputs")
sys.path.insert(0, "/content/inputs")
import riva_colab as rc
print(rc.verify_inputs("/content/inputs")["datasets"])
""")

md("## Data, straight from the publisher")

code("""
import subprocess
if DATASET.startswith("fml"):
    subprocess.run([sys.executable, "/content/inputs/fetch_ranges.py",
                    "https://www.seanoe.org/data/00950/106148/data/120969.zip", "/content/fml.zip",
                    "--size", "@FML_SIZE@", "--sha256", "@FML_SHA@", "--piece-mb", "16"], check=True)
    ROOT = pathlib.Path("/content/data/fml_version2/single_sets")
    with zipfile.ZipFile("/content/fml.zip") as z:  # single_sets only: full_dataset repeats it
        names = [n for n in z.namelist() if n.startswith("fml_version2/single_sets/")]
        assert not any(".." in n.split("/") for n in names)
        z.extractall("/content/data", names)
else:
    ROOT = pathlib.Path("/content/data/tudgv")
    for name, md5 in (("images.zip", "624185713762424ec5ecc1409bf25e63"),
                      ("labels_txt.zip", "8d322296c8e51052a3ca69ab159c0f4f")):
        url = f"https://zenodo.org/api/records/13730228/files/{name}/content"
        subprocess.run(["wget", "-c", "-q", "--show-progress", "-O", f"/content/{name}", url], check=True)
        assert rc.digest(f"/content/{name}", "md5") == md5, name
        zipfile.ZipFile(f"/content/{name}").extractall(ROOT)

COCO = f"/content/coco_{DATASET}"
rc.build_coco(ROOT, "/content/inputs", DATASET, COCO)  # raises on any missing image or label mismatch
""")

md("""
## Official YOLOX: pinned commit, verified weights
YOLOX source: Megvii-BaseDetection/YOLOX (Apache-2.0). The COCO checkpoint is from release 0.1.1rc0. Its separate redistribution terms are unconfirmed.
The publisher gives no checksum; the SHA-256 below was computed from the official release URL on 2026-12-25.
The checkpoint loads with `weights_only=True`, so safe loading is left on.
""")

code("""
!test -d /content/YOLOX || git clone -q https://github.com/Megvii-BaseDetection/YOLOX /content/YOLOX
!git -C /content/YOLOX checkout -q @COMMIT@
head = subprocess.check_output(["git", "-C", "/content/YOLOX", "rev-parse", "HEAD"], text=True).strip()
assert head == "@COMMIT@", head
assert not subprocess.check_output(["git", "-C", "/content/YOLOX", "status", "--porcelain", "--untracked-files=no"])
assert "Apache License" in pathlib.Path("/content/YOLOX/LICENSE").read_text()[:200]
before = torch.__version__
!pip install -q loguru tabulate psutil thop ninja pycocotools tensorboard onnx
after = subprocess.check_output([sys.executable, "-c", "import torch; print(torch.__version__)"], text=True).strip()
assert after == before, f"pip changed torch from {before} to {after}; restart and investigate"
print(rc.check_torchvision())  # real package, matching build, CUDA ops
subprocess.run([sys.executable, "-c", "import thop, loguru, pycocotools, onnx, torch.utils.tensorboard"], check=True)
!wget -q -nc -P /content https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_s.pth
WEIGHTS = "/content/yolox_s.pth"
assert rc.digest(WEIGHTS) == "@WEIGHTS_SHA@", "checkpoint differs"
torch.load(WEIGHTS, map_location="cpu", weights_only=True)

import os
os.environ["PYTHONPATH"] = "/content/YOLOX"
sys.path.insert(0, "/content/YOLOX")
!cp /content/YOLOX/LICENSE "$OUT/YOLOX_LICENSE.txt"
!pip freeze > "$OUT/environment.txt"
""")

md("""
## GPU smoke test (64 train / 16 val images, 2 epochs)
Checks training, checkpoint save and safe reload, ONNX export, PyTorch/OpenCV parity, scoring and curves.
It never reads the test split. Its scores mean nothing.
""")

code("""
def train(exp_file, run_dir, batch, resume_from=None):
    cmd = [sys.executable, "/content/YOLOX/tools/train.py", "-f", exp_file, "-d", "1", "-b", str(batch), "--fp16"]
    cmd += ["--resume", "-c", resume_from] if resume_from else ["-c", WEIGHTS]
    subprocess.run(cmd, check=True, cwd="/content/YOLOX")
    log = pathlib.Path(run_dir) / "train_log.txt"
    assert "Training of experiment is done" in log.read_text(), f"training did not finish; see {log}"

SMOKE_OK = pathlib.Path(OUT) / f"smoke_passed_{DATASET}.json"
if SMOKE_APPROVED and LICENSE_APPROVED:
    !rm -rf /content/smoke
    rc.build_coco(ROOT, "/content/inputs", DATASET, "/content/smoke/coco",
                  limit={"train": 64, "val": 16}, parts=("train", "val"))
    rc.write_exp("/content/riva_smoke_exp.py", data_dir="/content/smoke/coco", size=SIZE, epochs=2, warmup=1,
                 no_aug=1, interval=1, log_every=1, seed=SEED, multiscale=0, name="smoke", out="/content/smoke/runs")
    train("/content/riva_smoke_exp.py", "/content/smoke/runs/smoke", SMOKE_BATCH)
    ck = "/content/smoke/runs/smoke/latest_ckpt.pth"
    torch.load(ck, map_location="cpu", weights_only=True)  # resume must stay possible safely
    rc.export_onnx("/content/riva_smoke_exp.py", ck, "/content/smoke/model.onnx")
    images = sorted(pathlib.Path("/content/smoke/coco/val2017").iterdir())[:8]
    result = rc.parity("/content/riva_smoke_exp.py", ck, "/content/smoke/model.onnx", images)
    rc.evaluate("/content/smoke/model.onnx", "/content/smoke/coco/annotations/instances_val2017.json",
                "/content/smoke/coco/val2017", "/content/smoke/eval", samples=4)
    rc.plot_curves("/content/smoke/runs/smoke", "/content/smoke/curves.png")
    SMOKE_OK.write_text(__import__("json").dumps(result))
    print("SMOKE TEST PASSED", result)
else:
    print("Skipped: needs SMOKE_APPROVED and LICENSE_APPROVED")
""")

md("## Full training (gated; resumes from Drive after a disconnect)")

code("""
NAME = f"riva_yolox_s_{DATASET}"
RUN = f"{OUT}/{NAME}"
rc.write_exp("/content/riva_full_exp.py", data_dir=COCO, size=SIZE, epochs=EPOCHS, warmup=3, no_aug=10,
             interval=5, log_every=20, seed=SEED, multiscale=5, name=NAME, out=OUT)
if AUDIT_APPROVED and SPLIT_APPROVED and LICENSE_APPROVED:
    assert SAVE_TO_DRIVE, "Full training requires persistent checkpoints"
    assert SMOKE_OK.exists(), "Run the smoke test first"
    latest = f"{RUN}/latest_ckpt.pth"
    train("/content/riva_full_exp.py", RUN, BATCH, latest if pathlib.Path(latest).exists() else None)
    rc.plot_curves(RUN, f"{RUN}/curves.png")
    from IPython.display import Image, display
    display(Image(f"{RUN}/curves.png"))
else:
    print("Training not approved: nothing was trained")
""")

md("## Export best checkpoint and check OpenCV parity (validation images)")

code("""
BEST, ONNX = f"{RUN}/best_ckpt.pth", f"{RUN}/{NAME}.onnx"
if pathlib.Path(BEST).exists():
    print("onnx sha256", rc.export_onnx("/content/riva_full_exp.py", BEST, ONNX))
    images = sorted(pathlib.Path(f"{COCO}/val2017").iterdir())[:20]
    result = rc.parity("/content/riva_full_exp.py", BEST, ONNX, images)
    pathlib.Path(f"{RUN}/parity.json").write_text(__import__("json").dumps(result, indent=2))
    print(result)
else:
    print("No trained checkpoint")
""")

md("""
## Final test-set evaluation, once
mAP50, mAP50-95, and precision/recall at confidence 0.35 and IoU 0.5 (fixed in advance), with overlays.
Do not change anything in response to these numbers and rerun. Amsterdam V2 is not used here.
On the Mac, load the model with `classes=("litter",), channels="bgr"`.
""")

code("""
if RUN_FINAL_TEST:
    assert pathlib.Path(f"{RUN}/parity.json").exists(), "Export and parity check first"
    report = rc.evaluate(ONNX, f"{COCO}/annotations/instances_test2017.json", f"{COCO}/test2017", f"{RUN}/test_eval")
    print(report)
    from IPython.display import Image, display
    for p in sorted(pathlib.Path(f"{RUN}/test_eval").glob("overlay_*"))[:6]:
        display(Image(str(p), width=640))
else:
    print("Test set untouched")
""")

notebook = {"cells": cells, "nbformat": 4, "nbformat_minor": 5,
            "metadata": {"accelerator": "GPU", "kernelspec": {"name": "python3", "display_name": "Python 3"}}}
out = HERE / "train_yolox_fml.ipynb"
out.write_text(json.dumps(notebook, indent=1) + "\n")
print(out.name, len(cells), "cells;", inputs_zip.name, digest(inputs_zip)[:16], datasets)
