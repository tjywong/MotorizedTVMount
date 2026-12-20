"""Run on your computer (not the board) to make another size of the body detection model.

    pip install ultralytics onnx onnxslim
    python3 export_model.py 224 384      # height width, multiples of 32

Saves python/yolov8n-pose-<h>x<w>.onnx; set MODEL_FILE in python/config.py to use it.
Wider is better at finding people far away and slower. Keep about 16:9 to match the camera.
"""
import os
import sys

from ultralytics import YOLO

HERE = os.path.dirname(os.path.abspath(__file__))
h, w = (int(v) for v in sys.argv[1:3]) if len(sys.argv) >= 3 else (224, 384)
path = YOLO("yolov8n-pose.pt").export(format="onnx", imgsz=(h, w), opset=12, simplify=True)
out = os.path.join(HERE, "python", f"yolov8n-pose-{h}x{w}.onnx")
os.replace(path, out)
print(f"Saved {out}")
