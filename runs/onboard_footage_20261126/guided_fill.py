"""Add the frames the full-frame detector pass missed next to an accepted track.

    .venv-seeker-train-gpu/bin/python runs/onboard_footage_20261126/guided_fill.py

From each end of every accepted track, step outwards one frame at a time: crop 640x640 at full
resolution around the last box, run the same detector at conf 0.05, and keep the box nearest the
last one if it is close and of similar size. Stop after 4 misses in a row or at another labelled
frame. Rows are marked src=guided: they are the frames the detector was least sure of, so they are
the most useful and the most in need of a look. REJECT lists tracks thrown out after viewing.
"""
import collections, csv
import cv2, numpy as np
from ultralytics import YOLO

ROOT = "data/own_target/onboard_20261126"
REJECT = {("video_20261126T191957Z", 14): "loose box among lanterns", ("video_20261126T200714Z", 0): "a car; the target was not flying"}
rows = [r for r in csv.DictReader(open(f"{ROOT}/tracks.csv")) if (r["video"], int(r["track"])) not in REJECT]
meta = {(r["video"], int(r["frame"])): r for r in csv.DictReader(open(f"{ROOT}/frames_meta.csv"))}
m = YOLO("scripts/seeker/weights/drone_yolo11x.pt")
have = {(r["video"], int(r["frame"])) for r in rows}
tr = collections.defaultdict(list)
for r in rows:
    r["src"] = "track"; tr[(r["video"], int(r["track"]))].append(r)
W, H, new = 1920, 1200, []
def step(v, f, box):
    im = cv2.imread(f"{ROOT}/{v}/frames/f{f:06d}.jpg")
    if im is None: return None
    cx, cy = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2; ps = max(box[2] - box[0], box[3] - box[1])
    ax, ay = int(min(max(0, cx - 320), W - 640)), int(min(max(0, cy - 320), H - 640))
    res = m.predict(im[ay:ay + 640, ax:ax + 640], imgsz=640, conf=0.05, verbose=False, device=0)[0]
    best = None
    for b, c in zip(res.boxes.xyxy.cpu().numpy(), res.boxes.conf.cpu().numpy()):
        d = (b[0] + ax, b[1] + ay, b[2] + ax, b[3] + ay, float(c)); s = max(d[2] - d[0], d[3] - d[1])
        dist = np.hypot((d[0] + d[2]) / 2 - cx, (d[1] + d[3]) / 2 - cy)
        if dist < 0.35 * ps + 15 and 0.75 < s / ps < 1.33 and (best is None or dist < best[0]): best = (dist, d)
    return best[1] if best else None
for (v, ti), rs in sorted(tr.items()):
    for direction, r0 in ((-1, rs[0]), (1, rs[-1])):
        box = tuple(float(r0[k]) for k in ("x0", "y0", "x1", "y1")); f = int(r0["frame"]); miss = 0
        while miss < 4:
            f += direction
            if (v, f) in have or (v, f) not in meta: break
            d = step(v, f, box)
            if d is None: miss += 1; continue
            miss = 0; box = d[:4]; have.add((v, f)); mm = meta[(v, f)]
            new.append(dict(video=v, frame=f, track=ti, x0=round(d[0], 1), y0=round(d[1], 1), x1=round(d[2], 1), y1=round(d[3], 1), conf=round(d[4], 3),
                            long_side_px=round(max(d[2] - d[0], d[3] - d[1]), 1), gps_range_m=mm["tgt_range_m"], px_from_gps_pred="", tgt_armed=mm["tgt_armed"],
                            blur_px=mm["blur_px"], turn_rate_dps=mm["turn_rate_dps"], speed_ms=mm["speed_ms"], src="guided"))
allr = sorted(rows + new, key=lambda r: (r["video"], int(r["frame"])))
with open(f"{ROOT}/labels_all.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, list(allr[0].keys())); w.writeheader(); w.writerows(allr)
for v in sorted({r["video"] for r in allr}):
    print(v, "track", sum(r["video"] == v and r["src"] == "track" for r in allr), "guided", sum(r["video"] == v and r["src"] == "guided" for r in allr))
