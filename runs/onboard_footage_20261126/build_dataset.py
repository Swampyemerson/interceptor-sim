"""Assemble the onboard set of 2026-11-26 from labels_all.csv: YOLO images/labels (hard links, no copies),
an index with the log cross-reference per frame, and the box-size-against-GPS-range numbers.

    .venv/bin/python runs/onboard_footage_20261126/build_dataset.py
"""
import collections, csv, json, os, shutil
import cv2
import numpy as np

ROOT = "data/own_target/onboard_20261126"; DS = f"{ROOT}/dataset"; W, H, F = 1920, 1200, 1140.0
NO_TARGET = ["video_20261126T190315Z", "video_20261126T190531Z", "video_20261126T200714Z"]   # no target log, none seen
DROP = lambda r: r["src"] == "guided" and r["video"] == "video_20261126T191957Z" and r["track"] == "6" and int(r["frame"]) < 1419   # viewed: boxes off the drone
lab = [r for r in csv.DictReader(open(f"{ROOT}/labels_all.csv")) if not DROP(r)]
meta = {(r["video"], int(r["frame"])): r for r in csv.DictReader(open(f"{ROOT}/frames_meta.csv"))}
fired = collections.Counter()
for r in csv.DictReader(open(f"{ROOT}/teacher_boxes.csv")):
    if max(float(r["x1"]) - float(r["x0"]), float(r["y1"]) - float(r["y0"])) < 700: fired[(r["video"], int(r["frame"]))] += 1
shutil.rmtree(DS, ignore_errors=True); os.makedirs(f"{DS}/images"); os.makedirs(f"{DS}/labels")
idx = []
def put(v, f, line):
    name = f"{v[6:]}_f{f:06d}"; os.link(f"{ROOT}/{v}/frames/f{f:06d}.jpg", f"{DS}/images/{name}.jpg")
    open(f"{DS}/labels/{name}.txt", "w").write(line); return name
for r in lab:
    v, f = r["video"], int(r["frame"]); x0, y0, x1, y1 = (float(r[k]) for k in ("x0", "y0", "x1", "y1")); m = meta[(v, f)]
    name = put(v, f, f"0 {(x0 + x1) / 2 / W:.6f} {(y0 + y1) / 2 / H:.6f} {(x1 - x0) / W:.6f} {(y1 - y0) / H:.6f}\n")
    kind = "target_flying" if m["tgt_armed"] == "1" else "target_on_ground"
    idx.append(dict(name=name, video=v, frame=f, kind=kind, label_from=r["src"], conf=r["conf"], long_side_px=r["long_side_px"], x0=x0, y0=y0, x1=x1, y1=y1,
                    cut_by_edge=int(x0 < 2 or y0 < 2 or x1 > W - 2 or y1 > H - 2), gps_range_m=m["tgt_range_m"], own_speed_ms=m["speed_ms"], own_turn_dps=m["turn_rate_dps"],
                    own_height_m=m["height_m"], own_armed=m["armed"], roll=m["roll"], pitch=m["pitch"], blur_px=m["blur_px"], exposure_us=m["exposure_us"], utc=m["utc"]))
n_dark = collections.Counter()
for v in NO_TARGET:
    for (vv, f), m in meta.items():
        if vv != v: continue
        # the first three videos of the day are black almost to the end (lens covered): a black frame teaches nothing
        if cv2.imread(f"{ROOT}/{v}/frames/f{f:06d}.jpg", cv2.IMREAD_REDUCED_GRAYSCALE_8).mean() < 30:
            n_dark[v] += 1; continue
        name = put(v, f, "")
        idx.append(dict(name=name, video=v, frame=f, kind="empty_detector_fired" if fired[(v, f)] else "empty", own_speed_ms=m["speed_ms"], own_turn_dps=m["turn_rate_dps"], own_height_m=m["height_m"],
                        own_armed=m["armed"], roll=m["roll"], pitch=m["pitch"], blur_px=m["blur_px"], exposure_us=m["exposure_us"], utc=m["utc"]))
keys = list(idx[0].keys())
with open(f"{DS}/index.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, keys); w.writeheader(); w.writerows(idx)
s = {"black_frames_left_out": dict(n_dark), "counts": dict(collections.Counter(r["kind"] for r in idx)), "by_video": {}, "label_from": dict(collections.Counter(r["label_from"] for r in idx if r.get("label_from")))}
for v in sorted({r["video"] for r in idx}): s["by_video"][v] = dict(collections.Counter(r["kind"] for r in idx if r["video"] == v))
pos = [r for r in idx if r["kind"] == "target_flying"]
side = np.array([float(r["long_side_px"]) for r in pos])
s["long_side_px_bins"] = {"under_32": int((side < 32).sum()), "32_to_64": int(((side >= 32) & (side < 64)).sum()), "64_to_128": int(((side >= 64) & (side < 128)).sum()), "128_to_256": int(((side >= 128) & (side < 256)).sum()), "256_up": int((side >= 256).sum())}
s["cut_by_edge"] = int(sum(r["cut_by_edge"] for r in pos))
ok = [r for r in pos if not r["cut_by_edge"] and r["gps_range_m"]]
sd = np.array([float(r["long_side_px"]) for r in ok]); g = np.array([float(r["gps_range_m"]) for r in ok])
span = sd * g / F                                   # apparent span in metres if the GPS range were exact
s["size_vs_gps_range"] = dict(frames=len(ok), focal_px_assumed=F, apparent_span_m_p10_p50_p90=[round(float(x), 2) for x in np.percentile(span, [10, 50, 90])],
    range_from_box_over_gps_range_p10_p50_p90=[round(float(x), 2) for x in np.percentile(np.median(span) / span, [10, 50, 90])],
    gps_range_m_p10_p50_p90=[round(float(x), 1) for x in np.percentile(g, [10, 50, 90])], corr_log_size_log_range=round(float(np.corrcoef(np.log(sd), np.log(g))[0, 1]), 2))
s["own_motion_on_positives"] = dict(speed_ms_p50_p90_max=[round(float(x), 1) for x in np.percentile([float(r["own_speed_ms"]) for r in pos], [50, 90, 100])],
    turn_dps_p50_p90_max=[round(float(x), 0) for x in np.percentile([float(r["own_turn_dps"]) for r in pos], [50, 90, 100])], own_armed_frames=int(sum(int(r["own_armed"]) for r in pos)))
json.dump(s, open("runs/onboard_footage_20261126/dataset_summary.json", "w"), indent=1); print(json.dumps(s, indent=1))
