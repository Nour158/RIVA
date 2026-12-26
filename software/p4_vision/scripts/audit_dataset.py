"""Read-only inventory for a proposed single-class YOLO detection dataset.
Never infer a train/val/test split from arbitrary adjacent video frames.
"""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
import math
from pathlib import Path

IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".webp", ".tif", ".tiff"}

def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024*1024), b""):
            h.update(chunk)
    return h.hexdigest()

def scan(root, extensions):
    return sorted(p for p in root.rglob("*") if p.is_file() and p.suffix.lower() in extensions
                  and not p.name.startswith("._") and "__MACOSX" not in p.parts)

def inspect_label(path, num_classes):
    errors, classes = [], Counter()
    try:
        lines = path.read_text(encoding="utf-8-sig").splitlines()
    except (OSError, UnicodeError) as e:
        return [f"read error: {e}"], classes
    for n,line in enumerate(lines,1):
        if not line.strip():
            continue
        try:
            fields = line.split()
            if len(fields)!=5:
                raise ValueError("expected YOLO class cx cy w h")
            cls = int(fields[0])
            x,y,w,h = map(float, fields[1:])
            if cls < 0 or cls >= num_classes:
                raise ValueError("class out of range")
            if not all(math.isfinite(i) for i in (x,y,w,h)):
                raise ValueError("non-finite coordinate")
            if not (0 <= x <= 1 and 0 <= y <= 1 and 0 < w <= 1 and 0 < h <= 1):
                raise ValueError("invalid normalized coordinates")
            if min(x-w/2,y-h/2) < -1e-5 or max(x+w/2,y+h/2) > 1+1e-5:
                raise ValueError("box exceeds image bounds")
            classes[cls] += 1
        except ValueError as e:
            errors.append(f"line {n}: {e}")
    return errors,classes

def audit(images, labels, num_classes=1):
    images,labels = Path(images),Path(labels)
    if not images.is_dir() or not labels.is_dir():
        raise ValueError("Image and label roots must both be existing directories")
    imgs, labs = scan(images,IMAGE_EXTS),scan(labels,{".txt"})
    # Match relative paths first. A unique stem fallback accommodates separate
    # archive nesting but refuses any ambiguous match.
    by_relative, by_stem = defaultdict(list),defaultdict(list)
    for p in labs:
        by_relative[p.relative_to(labels).with_suffix("").as_posix()].append(p)
        by_stem[p.stem].append(p)
    hashes=defaultdict(list)
    matched,missing,ambiguous,invalid,empty,classes=[],[],[],[],[],Counter()
    used=set()
    group_hints=Counter()
    for p in imgs:
        rel=p.relative_to(images).as_posix()
        group_hints[p.relative_to(images).parent.as_posix()] += 1
        hashes[digest(p)].append(rel)
        key=p.relative_to(images).with_suffix("").as_posix()
        choices=by_relative.get(key) or by_stem.get(p.stem,[])
        if not choices:
            missing.append(rel)
            continue
        if len(choices)!=1 or choices[0] in used:
            ambiguous.append(rel)
            continue
        lab=choices[0];used.add(lab)
        errs,c=inspect_label(lab,num_classes)
        row={"image":rel,"label":lab.relative_to(labels).as_posix()}
        matched.append(row)
        if errs:
            invalid.append({**row,"errors":errs})
        else:
            classes.update(c)
            if not c:
                empty.append(rel)
    duplicate_groups=[v for v in hashes.values() if len(v)>1]
    return {"image_count":len(imgs),"label_count":len(labs),"paired_count":len(matched),
            "valid_annotations_by_class":dict(classes),"missing_labels":missing,
            "ambiguous_pairs":ambiguous,"invalid_annotations":invalid,"empty_label_images":empty,
            "unpaired_labels":[p.relative_to(labels).as_posix() for p in labs if p not in used],
            "exact_duplicate_images":duplicate_groups,"directory_group_hints":dict(group_hints),
            "example_image_paths":[p.relative_to(images).as_posix() for p in imgs[:20]],
            "example_label_paths":[p.relative_to(labels).as_posix() for p in labs[:20]],
            "pairs":matched,
            "limitations":"SHA-256 exact duplicates only; no near-duplicate scan, image decoding, label correctness or session split verified. Empty labels require semantic audit before use as negatives."}

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--images",required=True,type=Path)
    p.add_argument("--labels",required=True,type=Path)
    p.add_argument("--classes",default=1,type=int)
    p.add_argument("--output",required=True,type=Path)
    a=p.parse_args()
    if a.classes<=0: p.error("--classes must be positive")
    result=audit(a.images,a.labels,a.classes)
    a.output.parent.mkdir(parents=True,exist_ok=True)
    with a.output.open("x",encoding="utf-8") as f:
        json.dump(result,f,indent=2)
        f.write("\n")
    for key in ("image_count","label_count","paired_count","valid_annotations_by_class"):
        print(key,result[key])
    for key in ("missing_labels","ambiguous_pairs","invalid_annotations","empty_label_images","unpaired_labels","exact_duplicate_images"):
        print(key,len(result[key]))
    print("Report:",a.output)

if __name__=="__main__":
    main()
