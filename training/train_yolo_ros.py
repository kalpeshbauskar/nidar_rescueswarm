"""Train and export a YOLO person detector tailored for AI4ROS/yolo_ros (v5 C++/ONNX).

Uses GPU acceleration (when available) on datasets/nidar_person_v2, evaluates on
the validation and held-out test splits at 640x640, and exports:
  1. Static single-camera ONNX (opset=12, 1x3x640x640)
  2. Multi-camera dynamic-batch ONNX (opset=12, batchx3x640x640 with pinned H/W)

See ros2_ws/src/yolo_ros/docs/models.md for the AI4ROS/yolo_ros ONNX contract.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import time
from pathlib import Path

import onnx
import torch
from ultralytics import YOLO

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_DATA = REPO_ROOT / "datasets" / "nidar_person_v2" / "data.yaml"
DEFAULT_RUNS = REPO_ROOT / "runs" / "detect"
MODELS_YOLO_ROS = REPO_ROOT / "models" / "yolo_ros"
MODELS_V2 = REPO_ROOT / "models" / "nidar_person_v2"
MODELS_ROOT = REPO_ROOT / "models"


def ensure_person_class_name(pt_path: Path) -> None:
    """Ensure single-class checkpoints carry class 0 = 'person' instead of 'item'."""
    ckpt = torch.load(str(pt_path), map_location="cpu", weights_only=False)
    changed = False
    for key in ("model", "ema"):
        mod = ckpt.get(key)
        if mod is not None and getattr(mod, "names", None) != {0: "person"}:
            mod.names = {0: "person"}
            changed = True
    if changed:
        torch.save(ckpt, str(pt_path))


def pin_dynamic_batch_hw(onnx_path: Path, imgsz: int = 640) -> None:
    """Pin H and W input axes to fixed imgsz while keeping batch axis symbolic."""
    model = onnx.load(str(onnx_path))
    for inp in model.graph.input:
        dims = inp.type.tensor_type.shape.dim
        if len(dims) == 4:
            for idx in (2, 3):
                dims[idx].ClearField("dim_param")
                dims[idx].dim_value = imgsz
    onnx.save(model, str(onnx_path))


def extract_metrics(metrics_obj) -> dict[str, float]:
    """Extract normalized detection metrics from an Ultralytics DetMetrics object."""
    return {
        "precision": round(float(metrics_obj.box.mp), 4),
        "recall": round(float(metrics_obj.box.mr), 4),
        "mAP50": round(float(metrics_obj.box.map50), 4),
        "mAP50_95": round(float(metrics_obj.box.map), 4),
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Train YOLO person detector for AI4ROS/yolo_ros")
    parser.add_argument("--weights", default="yolo26s.pt", help="Base checkpoint (e.g. yolo26s.pt, yolo11s.pt)")
    parser.add_argument("--data", type=Path, default=DEFAULT_DATA, help="Path to dataset data.yaml")
    parser.add_argument("--epochs", type=int, default=60, help="Training epochs for full convergence")
    parser.add_argument("--patience", type=int, default=15, help="Early-stopping patience")
    parser.add_argument("--batch", type=int, default=8, help="Batch size (8 fits safely on 4GB VRAM with AMP)")
    parser.add_argument("--workers", type=int, default=8, help="DataLoader worker processes")
    parser.add_argument("--cache", default="ram", choices=["ram", "disk", "false"], help="Dataset cache mode (ram uses system memory for faster epochs)")
    parser.add_argument("--imgsz", type=int, default=640, help="Square training and ONNX export size")
    parser.add_argument("--save-period", type=int, default=5, help="Save numbered checkpoints every N epochs")
    parser.add_argument("--name", default="nidar_person_yolo26s_ros", help="Run name under runs/detect")
    parser.add_argument("--opset", type=int, default=12, help="ONNX opset required by yolo_ros (12 recommended)")
    parser.add_argument("--resume", action="store_true", help="Resume interrupted run from runs/detect/<name>/weights/last.pt")
    parser.add_argument("--continue-weights", type=Path, default=None, help="Continue training for additional --epochs starting from an existing checkpoint (e.g. last.pt)")
    parser.add_argument("--export-only", action="store_true", help="Skip training; validate and export existing best.pt to yolo_ros ONNX")
    parser.add_argument("--promote", action="store_true", help="Copy exported best weights to models/person_best.* and models/nidar_person_v2/")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    device = "0" if torch.cuda.is_available() else "cpu"
    gpu_name = torch.cuda.get_device_name(0) if device == "0" else "cpu"
    run_dir = DEFAULT_RUNS / args.name
    last_pt = run_dir / "weights" / "last.pt"
    best_pt = run_dir / "weights" / "best.pt"

    train_minutes = 0.0
    if not args.export_only:
        t0 = time.monotonic()
        if args.resume:
            if not last_pt.exists():
                raise FileNotFoundError(f"Cannot --resume; checkpoint missing: {last_pt}")
            print(f"Resuming interrupted run from {last_pt} on device={device} ({gpu_name})")
            model = YOLO(str(last_pt))
            model.train(resume=True, device=device)
        else:
            raw_weights = str(args.continue_weights) if args.continue_weights else args.weights
            local_candidate = Path(__file__).resolve().parent / raw_weights
            start_weights = str(local_candidate) if not Path(raw_weights).exists() and local_candidate.exists() else raw_weights
            cache_val: str | bool = False if args.cache == "false" else args.cache
            print(
                f"Training {start_weights} on device={device} ({gpu_name}), imgsz={args.imgsz}, "
                f"batch={args.batch}, workers={args.workers}, cache={cache_val}, epochs={args.epochs}"
            )
            model = YOLO(start_weights)
            model.train(
                data=str(args.data),
                epochs=args.epochs,
                patience=args.patience,
                imgsz=args.imgsz,
                batch=args.batch,
                device=device,
                workers=args.workers,
                single_cls=True,
                cos_lr=True,
                amp=True,
                cache=cache_val,
                save_period=args.save_period,
                degrees=25.0,
                translate=0.10,
                scale=0.50,
                fliplr=0.50,
                flipud=0.15,
                mosaic=1.0,
                close_mosaic=10,
                mixup=0.05,
                project=str(DEFAULT_RUNS),
                name=args.name,
                exist_ok=True,
            )
        train_minutes = round((time.monotonic() - t0) / 60.0, 2)

    if not best_pt.exists():
        raise FileNotFoundError(f"Expected trained checkpoint not found: {best_pt}")

    ensure_person_class_name(best_pt)
    best_model = YOLO(str(best_pt))
    val_metrics = extract_metrics(
        best_model.val(data=str(args.data), split="val", imgsz=args.imgsz, device=device, verbose=False)
    )
    test_metrics = extract_metrics(
        best_model.val(data=str(args.data), split="test", imgsz=args.imgsz, device=device, verbose=False)
    )
    print(f"Val  @ {args.imgsz}: {val_metrics}")
    print(f"Test @ {args.imgsz}: {test_metrics}")

    MODELS_YOLO_ROS.mkdir(parents=True, exist_ok=True)
    stem = f"nidar_person_{Path(args.weights).stem}"
    dest_pt = MODELS_YOLO_ROS / f"{stem}.pt"
    shutil.copy2(best_pt, dest_pt)

    # 1) Static single-camera ONNX (batch=1, opset=12)
    static_export = Path(
        best_model.export(format="onnx", imgsz=args.imgsz, opset=args.opset, dynamic=False, simplify=True)
    )
    dest_static_onnx = MODELS_YOLO_ROS / f"{stem}.onnx"
    shutil.copy2(static_export, dest_static_onnx)

    # 2) Multi-camera batch-dynamic ONNX with pinned H/W=640 for AI4ROS/yolo_ros DetectionPlugin
    dyn_model = YOLO(str(best_pt))
    dyn_export = Path(
        dyn_model.export(format="onnx", imgsz=args.imgsz, opset=args.opset, dynamic=True, simplify=True)
    )
    dest_dyn_onnx = MODELS_YOLO_ROS / f"{stem}_dyn.onnx"
    shutil.copy2(dyn_export, dest_dyn_onnx)
    pin_dynamic_batch_hw(dest_dyn_onnx, imgsz=args.imgsz)

    if args.promote:
        MODELS_V2.mkdir(parents=True, exist_ok=True)
        shutil.copy2(dest_pt, MODELS_V2 / "person_best.pt")
        shutil.copy2(dest_static_onnx, MODELS_V2 / "person_best.onnx")
        shutil.copy2(dest_pt, MODELS_ROOT / "person_best.pt")
        shutil.copy2(dest_static_onnx, MODELS_ROOT / "person_best.onnx")
        print("Promoted checkpoint and static ONNX to models/person_best.* and models/nidar_person_v2/")

    summary = {
        "weights": args.weights,
        "dataset": str(args.data),
        "device": gpu_name,
        "imgsz": args.imgsz,
        "epochs_configured": args.epochs,
        "train_minutes": train_minutes,
        "val_metrics": val_metrics,
        "test_metrics": test_metrics,
        "artifacts": {
            "pt": str(dest_pt),
            "onnx_static": str(dest_static_onnx),
            "onnx_dynamic_batch": str(dest_dyn_onnx),
            "results_csv": str(run_dir / "results.csv"),
        },
    }
    summary_path = MODELS_YOLO_ROS / f"{stem}_metrics.json"
    summary_path.write_text(json.dumps(summary, indent=2) + "\n")
    print(f"Saved training summary to {summary_path}")


if __name__ == "__main__":
    main()
