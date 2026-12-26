"""Metrics and curves from a YOLOX train_log.txt.

    python scripts/training_curves.py TRAIN_LOG OUT_DIR
"""
import csv
import re
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

LOSSES = ("total_loss", "iou_loss", "l1_loss", "conf_loss", "cls_loss")
ITER = re.compile(r"epoch: (\d+)/(\d+), iter: (\d+)/(\d+),.*?total_loss: ([\d.]+), iou_loss: ([\d.]+), "
                  r"l1_loss: ([\d.]+), conf_loss: ([\d.]+), cls_loss: ([\d.]+), lr: ([\d.e+-]+)")
METRIC = re.compile(r"Average (Precision|Recall)\s+\((AP|AR)\) @\[ IoU=([\d.:]+)\s*\| area=\s*(\w+) \| "
                    r"maxDets=\s*(\d+) \] = (-?[\d.]+)")


def parse(text):
    iterations, evals, epoch, current = [], {}, None, None
    for line in text.splitlines():
        m = ITER.search(line)
        if m:
            epoch = int(m[1])
            iterations.append({"epoch": epoch, "iter": int(m[3]), "iters_per_epoch": int(m[4]),
                               **{k: float(m[5 + i]) for i, k in enumerate(LOSSES)}, "lr": float(m[10])})
            continue
        m = METRIC.search(line)
        if m:
            key = f"{m[2]}_{m[3]}_{m[4]}_max{m[5]}"
            current = evals.setdefault(epoch, {"epoch": epoch})
            current[key] = float(m[6])
    return iterations, [evals[e] for e in sorted(evals)]


def write_csv(path, rows):
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main(log, out):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    text = Path(log).read_text()
    iterations, evals = parse(text)
    write_csv(out / "train_losses.csv", iterations)
    write_csv(out / "validation_metrics.csv", evals)

    epochs = sorted({r["epoch"] for r in iterations})
    mean = {k: [sum(r[k] for r in iterations if r["epoch"] == e) / sum(r["epoch"] == e for r in iterations)
                for e in epochs] for k in LOSSES}
    figure, (a, b) = plt.subplots(1, 2, figsize=(13, 4.8))
    for k in LOSSES:
        a.plot(epochs, mean[k], label=k)
    a.set(title="Training loss (mean of logged iterations)", xlabel="epoch")
    a.legend()
    x = [r["epoch"] for r in evals]
    ap, ap50 = [r["AP_0.50:0.95_all_max100"] for r in evals], [r["AP_0.50_all_max100"] for r in evals]
    b.plot(x, ap50, marker="o", label="mAP@50")
    b.plot(x, ap, marker="o", label="mAP@50:95")
    best = max(range(len(ap)), key=ap.__getitem__)
    b.axvline(x[best], linestyle="--", color="gray", label=f"best epoch {x[best]} ({ap[best]:.3f})")
    b.set(title="Validation (FML, recording date 2024-10-06)", xlabel="epoch", ylim=(0, 1))
    b.legend()
    for axis in (a, b):
        axis.grid(alpha=0.3)
    figure.tight_layout()
    figure.savefig(out / "training_curves.png", dpi=150)
    done = re.search(r"Training of experiment is done and the best AP is ([\d.]+)", text)
    print(f"{len(iterations)} loss rows, {len(evals)} evaluations, best epoch {x[best]} AP {ap[best]} "
          f"AP50 {ap50[best]}, last epoch {x[-1]} AP {ap[-1]} AP50 {ap50[-1]}; "
          f"log says done, best AP {done[1] if done else 'NOT FOUND'}")


if __name__ == "__main__":
    main(*sys.argv[1:3])
