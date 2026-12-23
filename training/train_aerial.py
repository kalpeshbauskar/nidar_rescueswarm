#!/usr/bin/env python3
"""Fine-tune YOLO for small people seen from above, then test it honestly.

    python3 training/train_aerial.py --data datasets/nidar_aerial/data.yaml
    python3 training/train_aerial.py --data ... --base yolo11s.pt --batch 8      (more accurate, slower)

Tiles are 640 px cut at full resolution, so train at 640 and fly at imgsz 1280:
a person has the same size in pixels in both. For a Jetson speed-up, afterwards run
ON THE JETSON:  yolo export model=person_best.pt format=engine imgsz=960,1280 half=True
"""
import argparse, json, shutil
from pathlib import Path
import torch
from ultralytics import YOLO

REPO = Path(__file__).resolve().parent.parent
ap = argparse.ArgumentParser()
ap.add_argument("--data", required=True)
ap.add_argument("--base", default=str(REPO / "models/nidar_person_v2/person_best.pt"), help="start from the model you already trained")
ap.add_argument("--epochs", type=int, default=60)
ap.add_argument("--batch", type=int, default=16, help="use 8 on a 4 GB graphics card")
ap.add_argument("--workers", type=int, default=4)
ap.add_argument("--name", default="aerial")
ap.add_argument("--freeze", type=int, default=0)
ap.add_argument("--lr0", type=float, default=0.002)
a = ap.parse_args()

gpu = torch.cuda.is_available()
if not gpu:
    print("No GPU found: this will take many hours. Kaggle gives free GPU time.")
m = YOLO(a.base)
m.train(data=a.data, epochs=a.epochs, patience=15, imgsz=640, batch=a.batch, workers=a.workers, device=0 if gpu else "cpu",
        single_cls=True, optimizer="AdamW", lr0=a.lr0, cos_lr=True, warmup_epochs=1, freeze=a.freeze or None,
        # seen from above, every direction is valid, so rotate and flip fully
        degrees=180, fliplr=.5, flipud=.5, scale=.4, translate=.1, mosaic=.5, close_mosaic=max(1, a.epochs // 6),
        # sim people wear only three outfits: change colours strongly so YOLO learns shape, not "blue shirt"
        hsv_h=.3, hsv_s=.7, hsv_v=.5,
        project=str(REPO / "runs/detect"), name=a.name, exist_ok=True)
best = Path(m.trainer.best)
r = YOLO(str(best)).val(data=a.data, split="val", imgsz=640, verbose=False)
out = REPO / "models/nidar_aerial"
out.mkdir(parents=True, exist_ok=True)
shutil.copy2(best, out / "person_best.pt")
info = {"base": Path(a.base).name, "epochs": a.epochs, "precision": round(float(r.box.mp), 3), "recall": round(float(r.box.mr), 3),
        "mAP50": round(float(r.box.map50), 3)}
(out / "metrics.json").write_text(json.dumps(info, indent=2) + "\n")
print("Saved", out / "person_best.pt", info)
