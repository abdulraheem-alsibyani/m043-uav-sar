"""Trains the RGB person detector on VisDrone2019 (run on a Kaggle T4 GPU).

VisDrone is built into Ultralytics and downloads on first use. Classes 0
(pedestrian) and 1 (people) are the ones the ground station uses.
100 epochs take about 2.6 hours on one T4. The weights land in
runs/visdrone_yolo26n/weights/best.pt.
"""
from ultralytics import YOLO

model = YOLO("yolo26n.pt")
model.train(data="VisDrone.yaml", epochs=100, imgsz=640, batch=32, device=0,
            project="runs", name="visdrone_yolo26n", patience=20)
