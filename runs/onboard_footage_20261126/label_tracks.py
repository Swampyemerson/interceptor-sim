"""Candidate target boxes for the MOVING onboard camera: detector proposals linked into tracks.

    .venv/bin/python runs/onboard_footage_20261126/label_tracks.py

The static-camera labeller cannot be used (the whole picture moves). Here a public drone detector
(drone_yolo11x, conf 0.10, 1280 input) proposes boxes on every frame and a box is kept only as part of
a track: boxes that follow one another frame to frame, without a break of more than 3 frames, at least 8 long, with at least 3 confident members,
and a size that agrees within 3x with the GPS range between the two aircraft.
These are DETECTOR-PROPOSED labels: they carry the teacher's blind spots (frames it missed are absent)
and must be looked at before training. Videos with no target flying are the control: any track
accepted there is a false label, and its frames are hard negatives.
Writes tracks.csv (every accepted box) to data/own_target/onboard_20261126/ and prints the counts.
"""
import collections, csv, json
import numpy as np

ROOT = "data/own_target/onboard_20261126"
GIANT = 700          # the detector draws a ~956 px box in the lower right on most frames: an artefact, dropped
MIN_LEN, MIN_STRONG, STRONG, COAST = 8, 3, 0.5, 3
F_PX, SPAN_M, SIZE_RATIO = 1140.0, 0.45, 3.0   # range implied by the box (focal * span / long side) must be within 3x of the GPS range
b = collections.defaultdict(lambda: collections.defaultdict(list)); n_giant = 0
for r in csv.DictReader(open(f"{ROOT}/teacher_boxes.csv")):
    x0, y0, x1, y1, c = (float(r[k]) for k in ("x0", "y0", "x1", "y1", "conf"))
    if max(x1 - x0, y1 - y0) >= GIANT:
        n_giant += 1; continue
    b[r["video"]][int(r["frame"])].append((x0, y0, x1, y1, c))
meta = collections.defaultdict(dict)
for r in csv.DictReader(open(f"{ROOT}/frames_meta.csv")):
    meta[r["video"]][int(r["frame"])] = r
out, summ = [], {"giant_boxes_dropped": n_giant, "videos": {}}
for v in sorted(meta):
    live, done = [], []
    for f in sorted(b[v]):
        dets = sorted(b[v][f], key=lambda d: -d[4]); used = set()
        for tr in live:
            if f - tr[-1][0] > COAST: continue
            px0, py0, px1, py1, _ = tr[-1][1]; ps = max(px1 - px0, py1 - py0); best = None
            for j, d in enumerate(dets):
                if j in used: continue
                s = max(d[2] - d[0], d[3] - d[1]); dist = np.hypot((d[0] + d[2] - px0 - px1) / 2, (d[1] + d[3] - py0 - py1) / 2)
                gap = f - tr[-1][0]
                if dist < 0.5 * ps + 25 * gap and 0.6 < s / ps < 1.67 and (best is None or dist < best[0]): best = (dist, j)
            if best: tr.append((f, dets[best[1]])); used.add(best[1])
        for j, d in enumerate(dets):
            if j not in used: live.append([(f, d)])
        done += [t for t in live if f - t[-1][0] > COAST]; live = [t for t in live if f - t[-1][0] <= COAST]
    done += live
    good, n_size = [], 0
    for t in done:
        if len(t) < MIN_LEN or sum(d[4] >= STRONG for _, d in t) < MIN_STRONG: continue
        ratio = [F_PX * SPAN_M / max(d[2] - d[0], d[3] - d[1]) / float(meta[v][f]["tgt_range_m"]) for f, d in t if meta[v][f]["tgt_range_m"]]
        if ratio and not (1 / SIZE_RATIO <= float(np.median(ratio)) <= SIZE_RATIO):
            n_size += 1; continue
        good.append(t)
    frames = collections.Counter(f for t in good for f, _ in t)
    tflying = sum(1 for m in meta[v].values() if m["tgt_armed"] == "1")
    nb = 0
    for ti, t in enumerate(good):
        for f, d in t:
            if frames[f] > 1: continue                      # two accepted tracks on one frame: ambiguous, dropped
            m = meta[v][f]; side = max(d[2] - d[0], d[3] - d[1])
            off = round(float(np.hypot((d[0] + d[2]) / 2 - float(m["u_pred"]), (d[1] + d[3]) / 2 - float(m["v_pred"]))), 0) if m["u_pred"] else ""
            # range from the box, if the target's 0.33 m motor-to-motor span fills the long side: a rough check on the GPS range
            out.append(dict(video=v, frame=f, track=ti, x0=d[0], y0=d[1], x1=d[2], y1=d[3], conf=d[4], long_side_px=round(side, 1),
                            gps_range_m=m["tgt_range_m"], px_from_gps_pred=off, tgt_armed=m["tgt_armed"], blur_px=m["blur_px"], turn_rate_dps=m["turn_rate_dps"], speed_ms=m["speed_ms"]))
            nb += 1
    summ["videos"][v] = dict(frames=len(meta[v]), frames_target_flying_per_log=tflying, detector_frames_any_box=len(b[v]), tracks_formed=len(done), tracks_accepted=len(good), tracks_rejected_size_vs_gps=n_size,
                             boxes_accepted=nb, ambiguous_frames_dropped=sum(1 for c in frames.values() if c > 1))
    print(v, summ["videos"][v])
keys = list(out[0].keys())
with open(f"{ROOT}/tracks.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, keys); w.writeheader(); w.writerows(out)
json.dump(summ, open("runs/onboard_footage_20261126/label_tracks_summary.json", "w"), indent=1)
