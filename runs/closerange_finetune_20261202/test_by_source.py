"""Test-split score per model with the empty frames split by flight, and a sheet of the false fires.
    .venv-seeker-train-gpu/bin/python runs/closerange_finetune_20261202/test_by_source.py
"""
import csv, json, cv2, numpy as np
from ultralytics import YOLO
D = "data/own_target/closerange_v1/test_view"; rows = list(csv.DictReader(open(f"{D}/index.csv")))
def iou(a, b):
    iw, ih = min(a[2], b[2]) - max(a[0], b[0]), min(a[3], b[3]) - max(a[1], b[1])
    return 0.0 if iw <= 0 or ih <= 0 else iw * ih / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - iw * ih)
out = {}
for w in ("v8n-color-640.pt", "v8n-color-640-closerange-v1.pt"):
    m = YOLO(f"scripts/seeker/weights/nn_tier/{w}"); hit = n = 0; ff = {"20261126T200714Z": [0, 0], "20261122T234739Z": [0, 0]}; ious = []; tiles = []
    for r in rows:
        im = cv2.imread(f"{D}/images/{r['name']}.jpg"); res = m.predict(im, imgsz=640, conf=0.25, verbose=False)[0]
        bs = res.boxes.xyxy.cpu().numpy(); cs = res.boxes.conf.cpu().numpy()
        if r["kind"] == "positive":
            gt = tuple(float(r[k]) for k in ("x0", "y0", "x1", "y1")); best = max([iou(b, gt) for b in bs], default=0.0); n += 1; hit += best >= 0.3; ious.append(best)
        else:
            k = r["name"][:16]; ff[k][1] += 1; ff[k][0] += len(bs) > 0
            if len(bs) and "closerange" in w and len(tiles) < 200:
                b = bs[int(np.argmax(cs))]; cx, cy = int((b[0] + b[2]) / 2), int((b[1] + b[3]) / 2); rr = int(max(60, max(b[2] - b[0], b[3] - b[1])))
                ax, ay = max(0, cx - rr), max(0, cy - rr); cr = im[ay:cy + rr, ax:cx + rr].copy(); cv2.rectangle(cr, (int(b[0]) - ax, int(b[1]) - ay), (int(b[2]) - ax, int(b[3]) - ay), (0, 255, 0), 1)
                cr = cv2.resize(cr, (200, 200)); cv2.putText(cr, "%s %.2f" % (r["name"][9:], cs.max()), (3, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (0, 255, 255), 1); tiles.append(cr)
    out[w] = dict(targets=n, found=int(hit), recall=round(float(hit) / n, 3), iou_median_when_found=round(float(np.median([i for i in ious if i >= 0.3])), 2) if hit else None,
                  empty_fired={k: f"{v[0]}/{v[1]}" for k, v in ff.items()})
    if tiles:
        pick = [tiles[int(i)] for i in np.linspace(0, len(tiles) - 1, min(len(tiles), 40))]
        while len(pick) % 8: pick.append(np.zeros((200, 200, 3), np.uint8))
        cv2.imwrite("data/own_target/closerange_v1/false_fires_finetuned.jpg", np.vstack([np.hstack(pick[i:i + 8]) for i in range(0, len(pick), 8)]))
    print(w, out[w], flush=True)
json.dump(out, open("runs/closerange_finetune_20261202/test_by_source.json", "w"), indent=1)
