"""Which target log and which interceptor log overlap each onboard video of 2026-11-26, in UTC.

    .venv/bin/python runs/onboard_footage_20261126/timeline.py

Clocks: target = GPS week + ms in its GPS records; interceptor log = time_utc_usec in sensor_gps;
video = recording_started_unix_approx (the Pi's clock) + frames.pts. Writes timeline.json and the
target's and interceptor's tracks as .npz in data/own_target/onboard_20261126/ (positions: not in git).
"""
import glob, json, os, sys
import numpy as np
from pymavlink import DFReader
from pyulog import ULog

OUT = "data/own_target/onboard_20261126"
GPS_EPOCH, LEAP = 315964800, 18
res = {"target_logs": [], "videos": []}
tgt = {}
for p in sorted(glob.glob("runs/target_flight_20261126/*.bin")):
    r = DFReader.DFReader_binary(p)
    rows, arm, pos = [], [], []
    while True:
        m = r.recv_match(type=["GPS", "ARM", "POS"])
        if m is None:
            break
        d = m.to_dict()
        if m.get_type() == "GPS" and d.get("I", 0) == 0 and d["Status"] >= 3:
            rows.append((GPS_EPOCH + d["GWk"] * 604800 + d["GMS"] / 1e3 - LEAP, d["TimeUS"] / 1e6, d["Lat"], d["Lng"], d["Alt"], d["Spd"], d["NSats"]))
        elif m.get_type() == "POS":
            pos.append((d["TimeUS"] / 1e6, d["Lat"], d["Lng"], d["RelHomeAlt"]))
        elif m.get_type() == "ARM":
            arm.append((d["TimeUS"] / 1e6, int(d["ArmState"])))
    a = np.array(rows)
    if len(a) == 0:
        res["target_logs"].append({"log": os.path.basename(p), "note": "no GPS fix records"}); continue
    off = float(np.median(a[:, 0] - a[:, 1]))
    armed = [[round(t + off, 1), s] for t, s in arm]
    name = os.path.basename(p)[:-4]
    tgt[name] = a
    np.savez(f"{OUT}/{name}_track.npz", utc=a[:, 0], lat=a[:, 2], lon=a[:, 3], alt=a[:, 4], spd=a[:, 5], arm=np.array(armed),
             pos_utc=np.array([x[0] for x in pos]) + off, pos_lat=np.array([x[1] for x in pos]), pos_lon=np.array([x[2] for x in pos]), pos_rel_alt=np.array([x[3] for x in pos]))
    res["target_logs"].append({"log": name, "utc_start": round(a[0, 0], 1), "utc_end": round(a[-1, 0], 1), "arm_events_utc": armed, "fixes": len(a)})
for d in sorted(glob.glob("sessions/video_20261126T*/")):
    meta = json.load(open(d + "meta.json"))
    pts = np.loadtxt(d + "frames.pts", comments="#") / 1e3
    v0 = meta["recording_started_unix_approx"]; v1 = v0 + float(pts[-1])
    ulg = glob.glob(f"runs/interceptor_flight*_20261126/fc_{meta['fc_log_stamp']}_*.ulg")
    row = {"video": os.path.basename(d[:-1]), "utc_start": round(v0, 1), "utc_end": round(v1, 1), "frames": int(len(pts)), "interceptor_log": ulg[0] if ulg else None, "target": []}
    if ulg:
        u = ULog(ulg[0], message_name_filter_list=["sensor_gps"]); g = u.get_dataset("sensor_gps").data
        ok = g["time_utc_usec"] > 0
        row["interceptor_log_utc"] = [round(float(g["time_utc_usec"][ok][0]) / 1e6, 1), round(float(g["time_utc_usec"][ok][-1]) / 1e6, 1)]
        row["boot_to_utc_s"] = round(float(np.median(g["time_utc_usec"][ok] / 1e6 - g["timestamp"][ok] / 1e6)), 3)
    for name, a in tgt.items():
        k = (a[:, 0] >= v0) & (a[:, 0] <= v1)
        if k.any():
            row["target"].append({"log": name, "fixes_in_video": int(k.sum()), "speed_max_ms": round(float(a[k, 5].max()), 2), "alt_span_m": round(float(np.ptp(a[k, 4])), 1)})
    res["videos"].append(row)
json.dump(res, open("runs/onboard_footage_20261126/timeline.json", "w"), indent=1)
import datetime as dt
f = lambda s: dt.datetime.utcfromtimestamp(s).strftime("%H:%M:%S")
for t in res["target_logs"]:
    if "utc_start" in t: print(t["log"], f(t["utc_start"]), f(t["utc_end"]), "arm:", [(f(a), s) for a, s in t["arm_events_utc"]])
for v in res["videos"]:
    print(v["video"], f(v["utc_start"]), f(v["utc_end"]), v["frames"], "ulog", [f(x) for x in v.get("interceptor_log_utc", [])], "target:", v["target"])
