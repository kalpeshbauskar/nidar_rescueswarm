#!/usr/bin/env python3
"""Build the training set the drone really needs: small people seen from above.

Mixes three sources and cuts everything into 640x640 tiles at FULL resolution,
so a 25-pixel person stays 25 pixels instead of shrinking to 12.

  1. VisDrone   real drone photos (downloaded automatically, about 1.5 GB; research use, check its licence)
  2. simulator  made by capture_sim_dataset.py
  3. your own   photos from YOUR camera at YOUR height   <- the most valuable source

    python3 training/prepare_aerial_dataset.py --sim datasets/sim_aerial --out datasets/nidar_aerial
    ... --own datasets/own_flight     (folders: images/train images/val labels/train labels/val, YOLO format)
"""
import argparse, random, urllib.request, zipfile
from pathlib import Path
import cv2

URL = "https://github.com/ultralytics/assets/releases/download/v0.0.0/VisDrone2019-DET-{}.zip"
IMG = {".jpg", ".jpeg", ".png"}
T = 640


def visdrone(root, split):
    d = root / f"VisDrone2019-DET-{split}"
    if not d.exists():
        root.mkdir(parents=True, exist_ok=True)
        z = root / f"{split}.zip"
        print("Downloading", URL.format(split), flush=True)
        urllib.request.urlretrieve(URL.format(split), z)
        with zipfile.ZipFile(z) as f:
            f.extractall(root)
        z.unlink()
    for a in sorted((d / "annotations").glob("*.txt")):
        good, bad = [], []
        for line in a.read_text().splitlines():
            x, y, w, h, score, cls, _, occ = map(int, line.strip(",").split(",")[:8])
            if cls in (1, 2) and score:                # pedestrian, people
                # too tiny or heavily hidden: neither a fair example nor empty ground
                (good if max(w, h) >= 12 and occ < 2 else bad).append((x, y, x + w, y + h))
            elif cls == 0 or not score:
                bad.append((x, y, x + w, y + h))       # "ignore" zones hold unlabelled people
        yield d / "images" / f"{a.stem}.jpg", good, bad


def yolo_folder(root, split):
    for p in sorted((root / "images" / split).glob("*")):
        if p.suffix.lower() not in IMG:
            continue
        lab = root / "labels" / split / f"{p.stem}.txt"
        if not lab.exists():
            print("  skipped, no label file:", p.name)  # an empty photo needs an EMPTY .txt
            continue
        yield p, [tuple(map(float, l.split()[1:5])) for l in lab.read_text().splitlines() if l.strip()], None


def tiles(img, good, bad, rng, tag, out, split, max_tiles, empties):
    H, W = img.shape[:2]
    if W < T or H < T:
        img = cv2.copyMakeBorder(img, 0, max(0, T - H), 0, max(0, T - W), cv2.BORDER_CONSTANT, value=(114,)*3)
        H, W = img.shape[:2]
    starts = []
    for g in rng.sample(good, min(len(good), max_tiles)):
        cx, cy = (g[0] + g[2]) / 2, (g[1] + g[3]) / 2
        starts.append((int(cx - rng.uniform(.1, .9) * T), int(cy - rng.uniform(.1, .9) * T)))
    if rng.random() < empties:
        starts.append((rng.randint(0, W - T), rng.randint(0, H - T)))
    n = m = 0
    seen = []
    for x0, y0 in starts:
        x0, y0 = min(max(x0, 0), W - T), min(max(y0, 0), H - T)
        if any(abs(x0 - a) + abs(y0 - b) < T // 2 for a, b in seen):
            continue
        seen.append((x0, y0))
        tile, lines = img[y0:y0+T, x0:x0+T].copy(), []
        for b in bad or []:                            # grey out what nobody labelled
            bx = [int(min(max(v, 0), T)) for v in (b[0]-x0, b[1]-y0, b[2]-x0, b[3]-y0)]
            if bx[2] > bx[0] and bx[3] > bx[1]:
                tile[bx[1]:bx[3], bx[0]:bx[2]] = 114
        for g in good:
            a = [min(max(v, 0), T) for v in (g[0]-x0, g[1]-y0, g[2]-x0, g[3]-y0)]
            w, h = a[2] - a[0], a[3] - a[1]
            if w > 3 and h > 3 and w * h > .4 * (g[2]-g[0]) * (g[3]-g[1]):
                lines.append(f"0 {(a[0]+a[2])/2/T:.6f} {(a[1]+a[3])/2/T:.6f} {w/T:.6f} {h/T:.6f}\n")
        name = f"{tag}_{x0}_{y0}"
        cv2.imwrite(str(out / "images" / split / f"{name}.jpg"), tile, [cv2.IMWRITE_JPEG_QUALITY, 93])
        (out / "labels" / split / f"{name}.txt").write_text("".join(lines))
        n, m = n + 1, m + len(lines)
    return n, m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--sim", type=Path)
    ap.add_argument("--own", type=Path)
    ap.add_argument("--no-visdrone", action="store_true")
    ap.add_argument("--visdrone-images", type=int, default=100000, help="use only this many VisDrone photos per split")
    ap.add_argument("--raw", type=Path, default=Path("datasets/visdrone_raw"))
    a = ap.parse_args()
    if a.out.exists():
        raise SystemExit(f"{a.out} already exists. Choose a new name so old tiles cannot mix in.")
    rng = random.Random(0)
    for split in ("train", "val"):
        for k in ("images", "labels"):
            (a.out / k / split).mkdir(parents=True, exist_ok=True)
        if not a.no_visdrone:
            items = list(visdrone(a.raw, split))
            rng.shuffle(items)
            n = m = 0
            for p, good, bad in items[:a.visdrone_images]:
                x = tiles(cv2.imread(str(p)), good, bad, rng, f"vd_{p.stem}", a.out, split, 2, .3)
                n, m = n + x[0], m + x[1]
            print(f"{split}: VisDrone  {n} tiles, {m} people", flush=True)
        for tag, root in (("sim", a.sim), ("own", a.own)):
            if root is None:
                continue
            n = m = 0
            for p, boxes, _ in yolo_folder(root, split):
                img = cv2.imread(str(p))
                H, W = img.shape[:2]
                good = [((x-w/2)*W, (y-h/2)*H, (x+w/2)*W, (y+h/2)*H) for x, y, w, h in boxes]
                r = tiles(img, good, None, rng, f"{tag}_{p.stem}", a.out, split, 2 if tag == "sim" else 6, .4 if good else 1)
                n, m = n + r[0], m + r[1]
            print(f"{split}: {tag:9s} {n} tiles, {m} people", flush=True)
    (a.out / "data.yaml").write_text(f"path: {a.out.resolve()}\ntrain: images/train\nval: images/val\nnc: 1\nnames:\n  0: person\n")
    print("Ready:", a.out / "data.yaml")


if __name__ == "__main__":
    main()
