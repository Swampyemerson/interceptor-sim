"""Clock offset and focal length of the nose camera from the footage itself: picture shift between
consecutive frames (centre of the frame, phase correlation) against the Pixhawk's gyro.

    .venv/bin/python runs/onboard_footage_20261126/gyro_flow.py VIDEO_NAME [tilt_deg]

At the picture centre a pure rotation moves the scene by f * rate * dt pixels, so the slope of
shift against gyro rate is the focal length in pixels and the lag of best correlation is the
clock offset between the Pi's video stamps and the log. Translation of the aircraft adds scatter
(near objects), not bias, as long as most of the centre is far away (sky, trees).
"""
import glob, json, sys
import cv2, numpy as np
from pyulog import ULog

name = sys.argv[1]; tilt = np.radians(float(sys.argv[2]) if len(sys.argv) > 2 else 19.0)
tl = {v["video"]: v for v in json.load(open("runs/onboard_footage_20261126/timeline.json"))["videos"]}[name]
pts = np.loadtxt(f"sessions/{name}/frames.pts", comments="#") / 1e3
fs = sorted(glob.glob(f"data/own_target/onboard_20261126/{name}/frames/*.jpg"))
n = min(len(fs), len(pts)); S = 0.5
prev, sh = None, []
win = None
for p in fs[:n]:
    g = cv2.imread(p, cv2.IMREAD_GRAYSCALE)[300:900, 480:1440]
    g = cv2.resize(g, None, fx=S, fy=S, interpolation=cv2.INTER_AREA).astype(np.float32)
    if win is None: win = cv2.createHanningWindow(g.shape[::-1], cv2.CV_32F)
    if prev is not None:
        (dx, dy), resp = cv2.phaseCorrelate(prev, g, win); sh.append((dx / S, dy / S, resp))
    prev = g
sh = np.array(sh); dt = np.diff(pts[:n]); tm = (pts[:n - 1] + pts[1:n]) / 2
rate_px = sh[:, :2] / dt[:, None]                      # px/s, picture motion
u = ULog(tl["interceptor_log"], message_name_filter_list=["vehicle_angular_velocity"]); a = u.get_dataset("vehicle_angular_velocity").data
tg = a["timestamp"] / 1e6 + tl["boot_to_utc_s"] - tl["utc_start"]      # gyro time on the video's clock
p, q, r = a["xyz[0]"], a["xyz[1]"], a["xyz[2]"]
wx, wy = q, np.sin(tilt) * p + np.cos(tilt) * r         # camera right-axis and down-axis rates
ok = (sh[:, 2] > 0.15) & (np.abs(rate_px).max(1) < 4000)
best = None
for lag in np.arange(-1.5, 1.5001, 0.005):
    gx = np.interp(tm + lag, tg, wy); gy = np.interp(tm + lag, tg, wx)
    c = (np.corrcoef(gx[ok], rate_px[ok, 0])[0, 1], np.corrcoef(gy[ok], rate_px[ok, 1])[0, 1])
    s = abs(c[0]) + abs(c[1])
    if best is None or s > best[0]: best = (s, lag, c)
_, lag, c = best
gx = np.interp(tm + lag, tg, wy); gy = np.interp(tm + lag, tg, wx)
fx = np.polyfit(gx[ok], rate_px[ok, 0], 1)[0]; fy = np.polyfit(gy[ok], rate_px[ok, 1], 1)[0]
out = dict(video=name, frames_used=int(ok.sum()), frames=int(n - 1), gyro_hz=round(1 / float(np.median(np.diff(tg))), 1), lag_s=round(float(lag), 3),
           corr_yaw=round(float(c[0]), 3), corr_pitch=round(float(c[1]), 3), f_px_from_yaw=round(float(fx), 1), f_px_from_pitch=round(float(fy), 1),
           gyro_rms_rad_s=[round(float(np.std(gx[ok])), 3), round(float(np.std(gy[ok])), 3)], tilt_assumed_deg=round(float(np.degrees(tilt)), 1))
print(json.dumps(out)); json.dump(out, open(f"runs/onboard_footage_20261126/gyro_flow_{name}.json", "w"), indent=1)
