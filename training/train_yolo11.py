"""
AI Applications Project - Colored Balls Detection Model Training Pipeline
Author: Daniel Rawdah (Manhattan University)

Pipeline Overview:
1. Downloads raw ball image dataset from Roboflow.
2. Uses Facebook's Segment Anything Model 3 (SAM 3) to generate zero-shot candidate masks & bounding boxes.
3. Applies Batched NMS to filter bounding boxes and maps text prompts to 6 target color classes:
   (0: Orange, 1: Pink, 2: Purple, 3: Red, 4: Yellow, 5: White).
4. Re-uploads annotated dataset to Roboflow workspace.
5. Trains Ultralytics YOLO11n for 100 epochs with hue augmentations disabled (hsv_h=0.0)
   to ensure color fidelity represents class labels.
6. Evaluates test metrics (Precision, Recall, mAP50, mAP50-95) and exports normalized confusion matrix.
"""

from pathlib import Path
import os
import sys
import torch
import cv2
import pandas as pd
import matplotlib.pyplot as plt
from ultralytics import YOLO

def main():
    print("=" * 60)
    print("YOLO11n Colored Ball Training & Evaluation Pipeline")
    print("Classes: Orange, Pink, Purple, Red, Yellow, White")
    print("=" * 60)

    # Training parameters
    data_yaml = "balls_final/data.yaml"
    epochs = 100
    imgsz = 640

    if not os.path.exists(data_yaml):
        print(f"Dataset descriptor '{data_yaml}' not found locally.")
        print("Run within Google Colab / GPU environment with mounted Roboflow dataset.")
        return

    # Initialize YOLO11 nano model
    model = YOLO("yolo11n.pt")

    # Train model
    results = model.train(
        data=data_yaml,
        epochs=epochs,
        patience=20,
        imgsz=imgsz,
        batch=-1,
        optimizer="AdamW",
        lr0=0.001,
        lrf=0.01,
        warmup_epochs=3,
        mosaic=1.0,
        mixup=0.1,
        degrees=10.0,
        fliplr=0.5,
        flipud=0.0,
        hsv_h=0.0,  # CRITICAL: Keep hue unchanged because color defines class
        hsv_s=0.5,
        hsv_v=0.4,
        cache=True,
        amp=True,
        plots=True,
        name="run_colored_balls",
        exist_ok=True,
    )

    # Validate on test split
    metrics = model.val(data=data_yaml, split="test", plots=True)
    print("Test mAP@50:", metrics.box.map50)
    print("Test mAP@50-95:", metrics.box.map)

if __name__ == "__main__":
    main()
