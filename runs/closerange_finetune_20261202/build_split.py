"""Train / validation / test split for the close-range own-target fine-tune. Whole flights are held out.

    .venv/bin/python runs/closerange_finetune_20261202/build_split.py

TRAIN: 26 Nov 19:19 flight (target flying) and the 19:33 video (target on the grass); 15 Nov ground
video, every third labelled frame; empty frames from the first two 22 Nov flights, every twelfth.
VALIDATION (for picking the checkpoint): the last 15% in time of each training source.
TEST (never trained or validated on): 26 Nov 19:30 flight (target flying); empty frames from the
26 Nov 20:07 flight and the third 22 Nov flight (dusk, lanterns lit), every fourth.
Images are hard links. Writes data/own_target/closerange_v1/ and split_summary.json here.
"""
import collections, csv, glob, json, os, shutil

D = "data/own_target"; OUT = f"{D}/closerange_v1"
shutil.rmtree(OUT, ignore_errors=True)
for s in ("train", "val", "test"):
    os.makedirs(f"{OUT}/images/{s}"); os.makedirs(f"{OUT}/labels/{s}")
n = collections.Counter(); test_rows = []
def put(split, name, img, label, row=None):
    os.link(img, f"{OUT}/images/{split}/{name}.jpg"); open(f"{OUT}/labels/{split}/{name}.txt", "w").write(label)
    n[(split, "target" if label else "empty")] += 1
    if split == "test": test_rows.append(dict(row or {}, name=name, kind="positive" if label else "negative"))
def tv(i, total): return "val" if i >= 0.85 * total else "train"
# 26 November onboard
ix = list(csv.DictReader(open(f"{D}/onboard_20261126/dataset/index.csv")))
for vid, split in (("video_20261126T191957Z", None), ("video_20261126T193327Z", None), ("video_20261126T193053Z", "test")):
    rs = [r for r in ix if r["video"] == vid and r["kind"].startswith("target")]
    for i, r in enumerate(rs):
        lab = open(f"{D}/onboard_20261126/dataset/labels/{r['name']}.txt").read()
        put(split or tv(i, len(rs)), r["name"], f"{D}/onboard_20261126/dataset/images/{r['name']}.jpg", lab, {k: r[k] for k in ("x0", "y0", "x1", "y1", "long_side_px")})
rs = [r for r in ix if r["video"] == "video_20261126T200714Z"][3::4]
for r in rs: put("test", r["name"], f"{D}/onboard_20261126/dataset/images/{r['name']}.jpg", "")
# 15 November ground video
g = f"{D}/video_20261115T182243Z_dense"; gi = list(csv.DictReader(open(f"{g}/index.csv")))
pos = [r for r in gi if r["kind"] == "positive"][::3]; neg = [r for r in gi if r["kind"] == "negative"]
for rs in (pos, neg):
    for i, r in enumerate(rs): put(tv(i, len(rs)), "g1115_" + r["name"], f"{g}/images/{r['name']}.jpg", open(f"{g}/labels/{r['name']}.txt").read())
# 22 November onboard, confirmed empty by the builder 2026-12-02
for vid, split, step in (("video_20261122T223350Z", None, 12), ("video_20261122T230121Z", None, 12), ("video_20261122T234739Z", "test", 4)):
    fs = sorted(glob.glob(f"{D}/onboard_no_target_20261122/{vid}/*.jpg"))[::step]
    for i, f in enumerate(fs): put(split or tv(i, len(fs)), f"{vid[6:]}_{os.path.basename(f)[:-4]}", f, "")
open(f"{OUT}/data.yaml", "w").write(f"path: {os.path.abspath(OUT)}\ntrain: images/train\nval: images/val\ntest: images/test\nnames:\n  0: drone\n")
os.makedirs(f"{OUT}/test_view", exist_ok=True); os.symlink("../images/test", f"{OUT}/test_view/images")
keys = ["name", "kind", "x0", "y0", "x1", "y1", "long_side_px"]
with open(f"{OUT}/test_view/index.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, keys); w.writeheader(); w.writerows(test_rows)
s = {f"{a}_{b}": c for (a, b), c in sorted(n.items())}
json.dump(s, open("runs/closerange_finetune_20261202/split_summary.json", "w"), indent=1); print(s)
