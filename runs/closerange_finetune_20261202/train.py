"""Fine-tune v8n-color-640 on data/own_target/closerange_v1. Launch setsid-detached; resumes from last.pt.
    setsid nohup .venv-seeker-train-gpu/bin/python runs/closerange_finetune_20261202/train.py > logs/nn_tier/closerange_v1.log 2>&1 &
"""
import os, shutil
from ultralytics import YOLO
RUNS = os.path.abspath("scripts/seeker/runs"); NAME = "closerange_v1"
last = f"{RUNS}/{NAME}/weights/last.pt"; best = f"{RUNS}/{NAME}/weights/best.pt"
try:
    if os.path.exists(last): YOLO(last).train(resume=True)
    else: raise FileNotFoundError
except Exception as e:
    if not (os.path.exists(best) and "nothing to resume" in str(e).lower()):
        YOLO("scripts/seeker/weights/nn_tier/v8n-color-640.pt").train(data="data/own_target/closerange_v1/data.yaml", imgsz=640, epochs=40, batch=32, seed=0,
                                                                     workers=4, single_cls=True, project=RUNS, name=NAME, exist_ok=True)
shutil.copy2(best, "scripts/seeker/weights/nn_tier/v8n-color-640-closerange-v1.pt"); print("CLOSERANGE_V1_DONE", flush=True)
