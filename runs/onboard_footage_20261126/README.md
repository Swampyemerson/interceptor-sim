# Onboard footage of 26 November, tied to both flight logs (worked 2026-12-02)

The interceptor's nose camera recorded seven videos on 26 November, the first day both
aircraft flew. This run pulls every frame, ties each one to the interceptor's log and the
target's log, labels the target where it can be labelled, and lists what would make the
next session's footage better. Images and positions are in
`data/own_target/onboard_20261126/` (not in git: they show the site). Scripts and summaries
are here.

## What came out

| | Frames |
|---|---|
| All frames extracted, seven videos | 26,093 |
| **Target flying, labelled** | **1,842** (1,181 from the 19:19 video, 661 from the 19:30 video) |
| Target sitting on the grass, labelled | 118 |
| Empty frames (20:07 video, target not flying, none seen) | 8,933, of which the public detector fired on 1,281 |
| Black frames left out (lens covered) | 2,669 in the two empty videos, plus 2,236 of the 19:18 video |
| Unlabelled frames in the target videos | about 10,300: the target may or may not be in them, so they are neither |

The set is `dataset/` (YOLO `images/` and `labels/`, hard links to the extracted frames) with
`dataset/index.csv`: one row per frame with the label source, box, GPS range to the target,
the interceptor's speed, turn rate, height, roll and pitch, exposure, and UTC time.

- Every labelled target is 64 pixels across or more (1,036 at 64 to 128, 613 at 128 to 256,
  193 larger). The two aircraft were 1 to 9 m apart all day. **Nothing here is the seeker's
  hard case (under 30 pixels).**
- The interceptor was slow when the target was in view: 0.4 m/s typical, 1.1 m/s at most,
  turning 11 degrees a second typically and 146 at most. Exposure was 0.1 ms, so motion blur
  is under a pixel.
- 60 labelled boxes are cut by the picture edge (flagged `cut_by_edge`).
- One yard, one afternoon, one light. Train on one flight and test on the other
  (19:19 against 19:30), never frames of one flight on both sides.

## How the labels were made, and how far to trust them

The static-camera labeller cannot be used on a moving camera. Instead
(`label_tracks.py`, `guided_fill.py`):

1. A public drone detector (`drone_yolo11x`, 1280 input, confidence 0.10) ran on all 26,093
   frames. It draws one giant box in the lower right of most frames (26,028 of them); those
   are dropped.
2. A box is kept only inside a track: boxes following one another with no break over 3
   frames, at least 8 long, at least 3 confident, and a size within 3x of what the GPS range
   between the aircraft implies.
3. From each end of each track the detector was run again on a full-resolution crop around
   the last box, to pick up frames the first pass missed (292 kept).
4. I looked at every track (start, two points inside, end) and at 96 of the crop-pass
   frames. Thrown out after looking: one track of loose boxes among the lanterns, and 166
   crop-pass frames where the box had slid off the drone onto a roofline.

- **Control:** the 20:07 video has no target. The first version of the rules accepted two
  tracks of parked and passing cars there; the final rules accept one (11 frames of a car),
  removed by hand. So a wrong track can still pass the rules, and the per-track look is part
  of the method.
- **These are detector-proposed labels.** A frame the detector could not see is absent, so
  the set leans towards easy views, and any recall measured on it is an upper bound.
- Looked at: 100 track samples and 96 crop-pass samples. Not looked at: the other 1,764.

## Cross-reference with the logs

`timeline.py`, `gyro_flow.py`, `project.py`.

- **Clocks.** Target log: GPS time. Interceptor log: GPS time. Video: the Pi's clock. The
  picture's rotation was matched against the Pixhawk's gyro on three videos; correlation
  0.94 to 0.995. **The video stamps are 0.50 to 0.52 s early** against the log, the same on
  all three. Every frame time in `frames_meta.csv` has that correction.
- **Which target log covers which video:** 19:18 and 19:19 videos = target log 2 (automatic
  course); 19:30 = log 5 (automatic course, target disarmed 19:32:15); 19:33 = log 5, target
  on the ground; 19:03, 19:05 and 20:07 = no target log.
- **Range per frame** is from the two GPS positions and each aircraft's own height above its
  take-off point (the two GPS heights disagree by metres). At 1 to 9 m apart, with 1.5 to
  2 m of GPS error on each aircraft, this range is rough and the predicted position in the
  picture is unusable: the GPS prediction put the target in the picture on about 2,100
  frames, and the detector found it on others. GPS is used here only as the 3x size check.

## Findings that matter outside this dataset

1. **The nose camera's view is narrower than the flight code's only intrinsics file
   assumes.** Picture shift against gyro rate gives a focal length of about 1,140 pixels at
   1920x1200 (pitch axis, three videos: 1,115, 1,141, 1,149; the yaw axis is noisier, 944 to
   1,241). That is about 80 degrees across at the picture centre. `configs/camera_intrinsics.json`
   is the simulator's 100 degree camera. This is the centre of the picture only and assumes
   no distortion; a checkerboard calibration settles it.
2. **Three of the seven videos are black.** The 19:03, 19:05 and 19:18 videos are black until
   the last 548 frames of the third, with the exposure at its 16.6 ms ceiling: the lens was
   covered. The 19:18 flight was a target pass with the automatic course running, and its
   footage is lost. Nothing on the aircraft checks that the picture is not black.
3. **GPS cannot grade a range estimate at these distances.** Box size against GPS range:
   correlation -0.62 (log-log); the target's apparent span comes out 0.32 to 0.73 m (10th to
   90th percentile) for an aircraft that is one size. A range-from-size estimator cannot be
   scored against this to better than about 40%.

## What would make the next footage worth more

In order of value for a detector that has to work:

1. **Distance.** Fly the target 10 to 40 m from the interceptor, against sky and against
   trees. All own-target footage so far is under 9 m.
2. **Checkerboard calibration of the nose camera** (`scripts/calibrate_camera.py --flip180`).
   It gives the true focal length and distortion, which the range estimate and the chase
   both use.
3. **A black-picture check** in the pre-flight go/no-go, so a covered lens stops the flight.
4. **A tag on the target** for the labelling passes. A decoded tag gives the box and the
   range to centimetres with no detector involved, which removes both the easy-view bias and
   the GPS problem in finding 3.
5. **One target-free flight at every site**, flown the same way, for empty frames nobody has
   to argue about.
6. **Other light:** low sun, overcast, into the sun.
7. **Interceptor at chase speed** with the target in view: everything here is under 1.1 m/s.

## Files

`timeline.json`, `gyro_flow_*.json`, `label_tracks_summary.json`, `dataset_summary.json`
here. In `data/own_target/onboard_20261126/`: `video_*/frames/`, `teacher_boxes.csv` (every
detector box), `frames_meta.csv` (log cross-reference for all 26,093 frames),
`tracks.csv`, `labels_all.csv`, `target_log*_track.npz`, `dataset/`.
Order to rerun: `timeline.py`, `gyro_flow.py VIDEO`, `project.py`, `detector_pass.py` (GPU venv),
`label_tracks.py`, `guided_fill.py`, `build_dataset.py`.

## Do the existing detectors work on this footage? (written 2026-12-02 BEFORE running)

Builder's question. Models: `v8n-color-640` (the one staged for the Hailo), `v8n-color-1280`,
`n-color`, `n-mono` (grey input), and the simulator-trained seeker `drone_finetuned_quad_v2`.
Tool `scripts/nn/eval_own_target.py`, full frame, confidence 0.25, hit = overlap 0.3 or better.
Frames: all 1,842 flying-target frames; every fourth empty frame of the 20:07 flight (2,234).

- **Prediction:** `v8n-color-640` recall 0.7 to 0.9 (the targets are bigger than on 15 November,
  where it scored 0.69), and it fires on 30 to 70% of empty frames (63% on 15 November).
  The simulator-trained seeker: under 0.3 recall.
- **"Working" means both:** recall 0.9 or better AND false fires on 5% of empty frames or fewer.
- **If recall is high and false fires are high:** the detector sees the target but cannot be
  trusted to steer; the fix is training on our own empty frames, which now exist.
- **If recall is under 0.6 at this size:** the detector does not transfer even at close range.
- **Bias to carry into any reading:** the labelled frames are the ones a larger detector of
  the same family found. Recall here is an upper bound, possibly a loose one.

### RESULT (`existing_detectors.json`; 1,842 flying-target frames, 2,233 empty frames)

| Model | Input | Targets found | 64 to 128 px | 128 px and up | Extra boxes on target frames | Empty frames fired on |
|---|---|---|---|---|---|---|
| `v8n-color-640` (staged for the Hailo) | 640 | **45%** (828) | 661/1036 | 167/806 | 910 | **59%** (1,318) |
| `v8n-color-1280` | 1280 | 49% (897) | 705/1036 | 192/806 | 1,047 | 55% (1,230) |
| `n-color` | 640 | 20% (377) | 287/1036 | 90/806 | 545 | 24% (546) |
| `n-mono` (grey) | 640 | 18% (326) | 221/1036 | 105/806 | 429 | 12% (257) |
| `drone_finetuned_quad_v2` (simulator-trained) | 640 | 0.1% (1) | 0/1036 | 1/806 | 1,513 | 22% (491) |

**Against what was written first.**
- `v8n-color-640` recall 0.7 to 0.9: **wrong.** It found 45%, lower than on 15 November (69%).
- False fires 30 to 70%: held (59%).
- Simulator-trained seeker under 0.3: held (one frame in 1,842).
- **None is working by the bar set** (90% found, 5% false). The best is half the recall and
  eleven times the false-fire rate.
- By the "under 0.6" line: the public-data detectors do not carry over to our target from
  the interceptor's own camera, even at close range.

**What the size split says.** Every model does worse on the bigger, closer target: the best
finds 68% at 64 to 128 px and 24% at 128 px and up. They were trained on small, distant
drones. I have not checked whether shrinking the picture before detection recovers the
close-range frames.

**Not separated:** how much of the drop from 15 November is the moving camera, the cluttered
low backgrounds (house, trees, fence) or the target's size. The 15 November frames were a
static camera looking up at sky.

**Remember the bias:** these frames are the ones a larger detector of the same family found,
so the true recall on every frame the target is in is lower than these numbers.
