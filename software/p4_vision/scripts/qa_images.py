"""Image-level QA to complement audit_dataset.py (which it does not replace).

Decodes every image, reports sizes, box statistics, near-duplicate pairs (dHash),
EXIF metadata, and writes annotated contact sheets. Never splits or edits data.
"""
import argparse
import json
import random
import re
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

EXTS = {".jpg", ".jpeg", ".png"}


def boxes_of(path):
    if not path.is_file():
        return []
    rows = [line.split() for line in path.read_text().splitlines() if line.strip()]
    return [tuple(map(float, r[1:])) for r in rows if len(r) == 5]


def draw(img, boxes, title, width=640):
    scale = width / img.shape[1]
    out = cv2.resize(img, (width, round(img.shape[0] * scale)), interpolation=cv2.INTER_AREA)
    h, w = out.shape[:2]
    for cx, cy, bw, bh in boxes:
        p1 = (round((cx - bw / 2) * w), round((cy - bh / 2) * h))
        p2 = (round((cx + bw / 2) * w), round((cy + bh / 2) * h))
        cv2.rectangle(out, p1, p2, (0, 0, 255), 2)
    cv2.rectangle(out, (0, 0), (w, 22), (0, 0, 0), -1)
    cv2.putText(out, f"{title} n={len(boxes)}", (6, 16), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 255), 1)
    return out


def sheet(tiles, path, cols=3):
    h = max(t.shape[0] for t in tiles)
    w = tiles[0].shape[1]
    canvas = np.zeros((h * -(-len(tiles) // cols), w * cols, 3), np.uint8)
    for i, t in enumerate(tiles):
        y, x = i // cols * h, i % cols * w
        canvas[y:y + t.shape[0], x:x + w] = t
    cv2.imwrite(str(path), canvas, [cv2.IMWRITE_JPEG_QUALITY, 88])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--images", type=Path, required=True)
    ap.add_argument("--labels", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--near", type=int, default=6, help="max dHash Hamming distance")
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    images = sorted(p for p in a.images.rglob("*") if p.suffix.lower() in EXTS and not p.name.startswith("._"))
    labels = {p.stem: p for p in a.labels.rglob("*.txt") if not p.name.startswith("._")}

    corrupt, sizes, names, hashes, counts, rel_area = [], Counter(), [], [], [], []
    small = {"under_16px_at_640": 0, "under_32px_at_640": 0}
    patterns = Counter()
    exif = 0
    for p in images:
        data = p.read_bytes()
        img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        truncated = p.suffix.lower() in {".jpg", ".jpeg"} and not data.rstrip(b"\0").endswith(b"\xff\xd9")
        if img is None or truncated:
            corrupt.append({"image": p.name, "reason": "decode failed" if img is None else "missing JPEG end marker"})
        if img is None:
            continue
        h, w = img.shape[:2]
        sizes[f"{w}x{h}"] += 1
        exif += b"Exif\0\0" in data[:65536]
        patterns[re.sub(r"\d+", "#", p.stem)] += 1
        g = cv2.resize(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (9, 8), interpolation=cv2.INTER_AREA)
        hashes.append((g[:, 1:] > g[:, :-1]).ravel())
        names.append(p)
        bx = boxes_of(labels.get(p.stem, Path("/nonexistent")))
        counts.append(len(bx))
        for _, _, bw, bh in bx:
            rel_area.append(bw * bh)
            side = (bw * w * bh * h) ** .5 * 640 / max(w, h)
            small["under_16px_at_640"] += side < 16
            small["under_32px_at_640"] += side < 32

    bits = np.array(hashes, dtype=np.int16)
    ones = bits.sum(1)
    dist = ones[:, None] + ones[None, :] - 2 * (bits @ bits.T)
    pairs = [(int(dist[i, j]), names[i].name, names[j].name)
             for i, j in zip(*np.where(np.triu(dist <= a.near, 1)))]
    pairs.sort()

    def q(values):
        return dict(zip(("min", "p25", "median", "p75", "max"),
                        (round(float(v), 6) for v in np.percentile(values, [0, 25, 50, 75, 100]))))

    report = {
        "images": len(images), "decoded": len(names), "corrupt_or_truncated": corrupt,
        "resolutions": dict(sizes.most_common()), "filename_patterns": dict(patterns.most_common(20)),
        "images_with_exif": exif, "boxes": len(rel_area), "boxes_per_image": q(counts),
        "images_without_boxes": counts.count(0), "box_area_fraction": q(rel_area),
        "small_boxes": {k: int(v) for k, v in small.items()},
        "near_duplicate_threshold": a.near, "near_duplicate_pairs": len(pairs),
        "images_in_a_near_duplicate_pair": len({n for _, x, y in pairs for n in (x, y)}),
        "near_duplicate_examples": pairs[:50],
    }
    (a.out / "image_qa.json").write_text(json.dumps(report, indent=2) + "\n")

    def tile(p):
        return draw(cv2.imread(str(p)), boxes_of(labels.get(p.stem, Path("/nonexistent"))), p.stem[:40])

    rng = random.Random(27)
    order = sorted(range(len(names)), key=lambda i: counts[i])
    sheet([tile(p) for p in rng.sample(names, min(9, len(names)))], a.out / "overlay_random.jpg")
    sheet([tile(names[i]) for i in order[:3] + order[len(order) // 2:][:3] + order[-3:]],
          a.out / "overlay_fewest_median_most.jpg")
    if pairs:
        by_name = {p.name: p for p in names}
        step = max(1, len(pairs) // 4)
        sheet([tile(by_name[n]) for _, x, y in pairs[::step][:4] for n in (x, y)],
              a.out / "near_duplicates.jpg", cols=2)
    print(json.dumps({k: v for k, v in report.items() if k != "near_duplicate_examples"}, indent=2))


if __name__ == "__main__":
    main()
