# Every usable frame of our own target, and the onboard frames without it (2026-12-02)

The builder asked for every frame possible from the target's flights for detector training.
Images are in `data/own_target/` (gitignored: they show the site). `summary.json` and
`index.csv` here are copies for the dense set.

## What exists now

| Set | Folder under `data/own_target/` | Images | Labels |
|---|---|---|---|
| 15 Nov ground video, 5 labels a second (the first harvest) | `video_20261115T182243Z/` | 484 with the target, 106 empty | boxes by motion |
| 15 Nov ground video, every frame with an accepted track | `video_20261115T182243Z_dense/` | 4,459 with the target, 294 empty | boxes by motion |
| 22 Nov interceptor nose camera, three flights, every frame | `onboard_no_target_20261122/` | 17,336 | none |

The dense set contains the first harvest's frames: do not train on both.

## Dense set

`scripts/nn/ground_video_labels.py`, same video and flight window as
`runs/own_target_20261115/`, with `--stride 1 --coast 60 --min-obs 40 --label-fps 60`
(every frame looked at; the track rules kept the same in seconds).

- 29,569 flight frames looked at; 4,940 had one accepted track clear of clutter; 2,734 dropped
  because the box touched the clutter mask; 21,689 dropped with no accepted track.
- **481 of the 4,940 were removed afterwards as wrong.** Two tracks had latched onto a fixed
  frayed wire at about (702, 647) px. All 24 sampled crops under 32 px were the wire. Rule:
  long side under 32 px, or box centre within 40 px of that point. Recorded in
  `summary.json` under `post_filter`.
- Left: 4,459 positives, 2,123 at 32 to 64 px and 2,336 at 64 px and up. Nothing under 32 px.
- Looked at after the removal: 48 kept crops spread through the flight, 48 of 48 the drone,
  plus 18 at the edges of the two affected tracks, all the drone. Not checked: the rest.
- Consecutive frames are 1/60 s apart and nearly identical, so this is far fewer than 4,459
  independent examples. It is still one session: all of it trains or all of it tests.
- The limits in `runs/own_target_20261115/README.md` all still hold (close range, biased to
  the drone against clear sky, static camera).

## Onboard frames, 22 November

Every frame of `sessions/video_20261122T{223350,230121,234739}Z/` written as JPEG
(5,237 + 8,635 + 3,464). The interceptor's own camera in flight over the yard: lanterns,
string lights, wires, trees, own motion. Those are the things the public-data model fired
on (63% of empty frames, `runs/own_target_20261115/README.md`).

**Not yet usable as negatives.** The rule is negatives only from footage known to be free of
the target. Twelve thumbnails per video showed no drone, and no target log exists for that
day, but the builder has not confirmed the target was put away. Many frames are the aircraft
sitting on the ground before and after the flight.

## Not collected

- **26 November, the day both aircraft flew.** The interceptor's videos for those flights are
  only on the Pi, which could not be reached on 2026-12-02 (laptop on another network).
- The target carries no camera; its own logs hold no pictures.

## Tool fix

The first dense run used all 30 GB of memory and was stopped: the tool kept up to 4,000 whole
frames for its check sheets. It now keeps only the patch each sheet draws. Self-test and
`tests/test_ground_video_labels.py` pass.
