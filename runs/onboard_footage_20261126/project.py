"""Per-frame cross-reference of the onboard video with both flight logs (2026-11-26).

    .venv/bin/python runs/onboard_footage_20261126/project.py [F_PX] [TILT_DEG] [LAG_S]

For every frame: the interceptor's attitude, speed and turn rate from its log, and, where a target
log overlaps, the target's GPS position turned into range, bearing and the pixel where it should
appear (pinhole, no distortion). GPS on both ends is good to about 1.5 to 2 m and height to several
metres, so the predicted pixel is a search region and a presence test, never a label.
Writes data/own_target/onboard_20261126/frames_meta.csv (positions inside: not in git).
"""
import csv, glob, json, sys
import numpy as np
from pyulog import ULog

F = float(sys.argv[1]) if len(sys.argv) > 1 else 1140.0
TILT = np.radians(float(sys.argv[2]) if len(sys.argv) > 2 else 19.0)
LAG = float(sys.argv[3]) if len(sys.argv) > 3 else 0.505
OUT = "data/own_target/onboard_20261126"; W, H = 1920, 1200
tl = json.load(open("runs/onboard_footage_20261126/timeline.json"))
rows = []
for v in tl["videos"]:
    name = v["video"]; meta = json.load(open(f"sessions/{name}/meta.json"))
    pts = np.loadtxt(f"sessions/{name}/frames.pts", comments="#") / 1e3
    t = v["utc_start"] + pts + LAG                                   # frame time on the GPS clock
    u = ULog(v["interceptor_log"], message_name_filter_list=["vehicle_attitude", "vehicle_global_position", "vehicle_local_position", "vehicle_angular_velocity", "vehicle_status"])
    b2u = v["boot_to_utc_s"]
    def ds(n): return u.get_dataset(n).data
    def at(d, k): return np.interp(t, d["timestamp"] / 1e6 + b2u, d[k])
    a, g, l, w, st = ds("vehicle_attitude"), ds("vehicle_global_position"), ds("vehicle_local_position"), ds("vehicle_angular_velocity"), ds("vehicle_status")
    q = np.stack([at(a, f"q[{i}]") for i in range(4)], 1); q /= np.linalg.norm(q, axis=1)[:, None]
    lat, lon, alt = at(g, "lat"), at(g, "lon"), at(g, "alt")
    spd = np.hypot(at(l, "vx"), at(l, "vy")); rate = np.sqrt(sum(at(w, f"xyz[{i}]") ** 2 for i in range(3)))
    armed = np.interp(t, st["timestamp"] / 1e6 + b2u, (st["arming_state"] == 2).astype(float)) > 0.5
    hgt = -at(l, "z")
    qw, qx, qy, qz = q.T                                            # body -> NED
    R = np.stack([np.stack([1 - 2 * (qy**2 + qz**2), 2 * (qx*qy - qz*qw), 2 * (qx*qz + qy*qw)], 1),
                  np.stack([2 * (qx*qy + qz*qw), 1 - 2 * (qx**2 + qz**2), 2 * (qy*qz - qx*qw)], 1),
                  np.stack([2 * (qx*qz - qy*qw), 2 * (qy*qz + qx*qw), 1 - 2 * (qx**2 + qy**2)], 1)], 1)
    roll = np.degrees(np.arctan2(R[:, 2, 1], R[:, 2, 2])); pitch = np.degrees(-np.arcsin(R[:, 2, 0])); yaw = np.degrees(np.arctan2(R[:, 1, 0], R[:, 0, 0]))
    tg = None
    for tv in v["target"]:
        z = np.load(f"{OUT}/{tv['log']}_track.npz"); tg = z
    for i in range(len(pts)):
        r = dict(video=name, frame=i, utc=round(t[i], 3), armed=int(armed[i]), height_m=round(hgt[i], 2), speed_ms=round(spd[i], 2), turn_rate_dps=round(np.degrees(rate[i]), 1),
                 roll=round(roll[i], 1), pitch=round(pitch[i], 1), yaw=round(yaw[i], 1), exposure_us=meta["applied_exposure_us"],
                 blur_px=round(F * rate[i] * (meta["applied_exposure_us"] if isinstance(meta["applied_exposure_us"], (int, float)) else 0) / 1e6, 2))
        if tg is not None and tg["utc"][0] <= t[i] <= tg["utc"][-1]:
            tsp = np.interp(t[i], tg["utc"], tg["spd"])
            tla, tlo, trel = (np.interp(t[i], tg["pos_utc"], tg[k]) for k in ("pos_lat", "pos_lon", "pos_rel_alt"))
            # height difference = each aircraft's own height above where it took off (same yard); the two GPS heights disagree by metres
            ned = np.array([(tla - lat[i]) * 111194.9, (tlo - lon[i]) * 111194.9 * np.cos(np.radians(lat[i])), -(trel - hgt[i])])
            b = R[i].T @ ned
            cam = np.array([b[1], np.sin(TILT) * b[0] + np.cos(TILT) * b[2], np.cos(TILT) * b[0] - np.sin(TILT) * b[2]])
            arm = tg["arm"]; flying = bool(len(arm)) and int(arm[arm[:, 0] <= t[i]][-1, 1]) == 1 if len(arm) and (arm[:, 0] <= t[i]).any() else False
            r.update(tgt_range_m=round(float(np.linalg.norm(ned)), 2), tgt_horiz_m=round(float(np.hypot(ned[0], ned[1])), 2), tgt_up_m=round(float(-ned[2]), 2), tgt_speed_ms=round(float(tsp), 2), tgt_armed=int(flying),
                     tgt_az_deg=round(float(np.degrees(np.arctan2(cam[0], cam[2]))), 1), tgt_el_deg=round(float(np.degrees(np.arctan2(-cam[1], np.hypot(cam[0], cam[2])))), 1))
            if cam[2] > 0.2:
                r.update(u_pred=round(W / 2 + F * cam[0] / cam[2], 1), v_pred=round(H / 2 + F * cam[1] / cam[2], 1))
        rows.append(r)
keys = ["video", "frame", "utc", "armed", "height_m", "speed_ms", "turn_rate_dps", "roll", "pitch", "yaw", "exposure_us", "blur_px", "tgt_range_m", "tgt_horiz_m", "tgt_up_m", "tgt_speed_ms", "tgt_armed", "tgt_az_deg", "tgt_el_deg", "u_pred", "v_pred"]
with open(f"{OUT}/frames_meta.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, keys); w.writeheader(); w.writerows(rows)
import collections
for name in sorted({r["video"] for r in rows}):
    rr = [r for r in rows if r["video"] == name]; tr = [r for r in rr if "tgt_range_m" in r]
    inf = [r for r in tr if "u_pred" in r and 0 <= r["u_pred"] < W and 0 <= r["v_pred"] < H]
    print(name, len(rr), "armed", sum(r["armed"] for r in rr), "exp", rr[0]["exposure_us"], "blur med/p95 %.1f/%.1f" % (np.median([r["blur_px"] for r in rr]), np.percentile([r["blur_px"] for r in rr], 95)),
          "| target rows", len(tr), "tgt flying", sum(r["tgt_armed"] for r in tr), "pred in picture", len(inf), ("range %.1f-%.1f med %.1f" % (min(r["tgt_range_m"] for r in tr), max(r["tgt_range_m"] for r in tr), np.median([r["tgt_range_m"] for r in tr])) if tr else ""))
