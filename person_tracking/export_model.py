from pathlib import Path
from ultralytics import YOLO
root=Path(__file__).resolve().parent
YOLO(str(root/'models/yolov8n.pt')).export(format='ncnn',imgsz=320,device='cpu')
