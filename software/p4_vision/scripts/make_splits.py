"""Propose group-based train/val/test manifests. Proposal only: moves no files.

Groups are whole TUD-GV experiments or whole FML recording sets; a group is never
divided. With --holdout-date, every group containing that date goes to test.
Leakage is then checked with exact hashes, a pixel-difference test and dHash.
"""
import argparse
import csv
import hashlib
import json
import random
import re
from collections import Counter, defaultdict
from pathlib import Path

import cv2
import numpy as np

PARTS = ("train", "val", "test")


def assign(groups, ratios, seed, forced=None):
    """groups: {id: image_count}. Largest first into the partition furthest below target."""
    total = sum(groups.values())
    target = {p: total * r for p, r in zip(PARTS, ratios)}
    out, have = {}, Counter()
    for g in sorted(forced or ()):
        out[g] = "test"
        have["test"] += groups[g]
    rest = sorted(g for g in groups if g not in out)
    random.Random(seed).shuffle(rest)
    rest.sort(key=lambda g: -groups[g])  # stable: seed only orders equal sizes
    for g in rest:
        part = max(PARTS, key=lambda p: (target[p] - have[p]) / target[p])
        out[g] = part
        have[part] += groups[g]
    return out


def thumbs(paths):
    small, bits, sha = [], [], []
    for p in paths:
        data = p.read_bytes()
        grey = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_GRAYSCALE)
        t = cv2.resize(grey, (96, 54), interpolation=cv2.INTER_AREA).astype(np.float32)
        h = cv2.resize(t, (9, 8), interpolation=cv2.INTER_AREA)
        small.append(t.ravel())
        bits.append((h[:, 1:] > h[:, :-1]).ravel())
        sha.append(hashlib.sha256(data).hexdigest())
    return np.array(small), np.array(bits, np.int16), sha


def leakage(parts, groups, small, bits, sha, near=6, mad=3.0):
    """Count similar image pairs that sit in different partitions / different groups."""
    parts, groups = np.array(parts), np.array(groups)
    ones = bits.sum(1)
    dist = ones[:, None] + ones[None, :] - 2 * (bits @ bits.T)
    out = Counter()
    by_hash = defaultdict(set)
    for h, p in zip(sha, parts):
        by_hash[h].add(p)
    out["exact_duplicates_across_partitions"] = sum(len(v) > 1 for v in by_hash.values())
    for i in range(len(parts) - 1):
        close = np.where(np.abs(small[i + 1:] - small[i]).mean(1) < mad)[0] + i + 1
        out["pixel_near_pairs_across_partitions"] += int((parts[close] != parts[i]).sum())
        out["pixel_near_pairs_across_groups"] += int((groups[close] != groups[i]).sum())
        hashed = np.where(dist[i, i + 1:] <= near)[0] + i + 1
        out[f"dhash{near}_pairs_across_partitions"] += int((parts[hashed] != parts[i]).sum())
    return dict(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", choices=("tudgv", "fml"), required=True)
    ap.add_argument("--root", type=Path, required=True,
                    help="tudgv: folder with images/ and labels_txt/; fml: single_sets folder")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--seed", type=int, default=27)
    ap.add_argument("--ratios", type=float, nargs=3, default=(0.70, 0.15, 0.15))
    ap.add_argument("--holdout-date", help="YYYYMMDD (FML filenames)")
    ap.add_argument("--group-by", choices=("set", "date"), default="set",
                    help="date: merge sets sharing a first recording date (stricter)")
    a = ap.parse_args()

    items = []  # (group, image, label)
    if a.dataset == "tudgv":
        for p in sorted((a.root / "images").glob("[!.]*.jpg")):
            items.append((p.stem.split("_")[0], p, a.root / "labels_txt" / (p.stem + ".txt")))
    else:
        for p in sorted(a.root.glob("set*/images/[!.]*.jpg")):
            items.append((p.parts[-3], p, p.parent.parent / "labels" / (p.stem + ".txt")))
    if not items:
        raise SystemExit("No images found")

    if a.group_by == "date":
        first = {}
        for g, p, _ in items:
            d = re.search(r"_(\d{8})_", p.name).group(1)
            first[g] = min(d, first.get(g, d))
        items = [(f"date{first[g]}", p, l) for g, p, l in items]
    sizes = Counter(g for g, _, _ in items)
    dates = defaultdict(set)
    for g, p, _ in items:
        m = re.search(r"_(\d{8})_", p.name)
        if m:
            dates[g].add(m.group(1))
    forced = [g for g in sizes if a.holdout_date in dates[g]] if a.holdout_date else []
    if a.holdout_date and not forced:
        raise SystemExit(f"No group recorded on {a.holdout_date}")
    where = assign(sizes, a.ratios, a.seed, forced)

    a.out.mkdir(parents=True, exist_ok=True)
    totals = {p: Counter(images=0, boxes=0, negatives=0) for p in PARTS}
    per_group = defaultdict(Counter)
    handles = {p: (a.out / f"{p}.csv").open("w", newline="") for p in PARTS}
    writers = {p: csv.writer(h) for p, h in handles.items()}
    for w in writers.values():
        w.writerow(("group", "image", "label", "boxes"))
    for g, image, label in items:
        boxes = sum(bool(l.strip()) for l in label.read_text().splitlines()) if label.is_file() else 0
        part = where[g]
        writers[part].writerow((g, image.relative_to(a.root).as_posix(),
                                label.relative_to(a.root).as_posix() if label.is_file() else "", boxes))
        for c in (totals[part], per_group[g]):
            c.update(images=1, boxes=boxes, negatives=int(boxes == 0))
    for h in handles.values():
        h.close()

    small, bits, sha = thumbs([p for _, p, _ in items])
    summary = {
        "status": "PROPOSAL for review; not used for training",
        "dataset": a.dataset, "seed": a.seed, "target_ratios": list(a.ratios),
        "holdout_date": a.holdout_date, "grouping": "experiment ID" if a.dataset == "tudgv" else {"set": "recording set", "date": "recording date"}[a.group_by],
        "partitions": {p: {**totals[p], "image_share": round(totals[p]["images"] / len(items), 3),
                           "groups": sorted(g for g in where if where[g] == p),
                           "dates": sorted({d for g in where if where[g] == p for d in dates[g]})}
                       for p in PARTS},
        "groups": {g: {**per_group[g], "partition": where[g], "dates": sorted(dates[g])} for g in sorted(sizes)},
        "leakage": leakage([where[g] for g, _, _ in items], [g for g, _, _ in items], small, bits, sha),
    }
    (a.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps({k: summary[k] for k in ("dataset", "holdout_date", "leakage")}, indent=2))
    for p in PARTS:
        s = summary["partitions"][p]
        print(p, "images", s["images"], f"({s['image_share']:.1%})", "boxes", s["boxes"],
              "negatives", s["negatives"], "groups", len(s["groups"]), "dates", s["dates"])


if __name__ == "__main__":
    main()
