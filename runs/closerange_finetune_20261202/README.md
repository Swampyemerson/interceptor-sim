# Close-range fine-tune on our own target (2026-12-02)

Builder's question: train the detector on the own-target frames we now have and see how it
does at close range. The 22 November onboard frames are empty by the builder's eye
(2026-12-02, three sheets of 20 frames), so they are used as empty frames.

## Split (whole flights held out; `build_split.py`, `split_summary.json`)

| | Target frames | Empty frames | From |
|---|---|---|---|
| Train | 2,369 | 1,234 | 26 Nov 19:19 flight and 19:33 (target on grass); 15 Nov ground video, every third frame; 22 Nov flights 1 and 2, every twelfth frame |
| Validation | 417 | 217 | the last 15% in time of each training source |
| **Test** | **661** | **3,099** | 26 Nov 19:30 flight; empty: 26 Nov 20:07 flight and 22 Nov flight 3 (dusk), every fourth frame |

Start: `v8n-color-640.pt` (the public-data model staged for the Hailo; same architecture).
640 input, 40 epochs, batch 32, one class. `train.py`.

## Written BEFORE training

- **Baseline** on the same test frames: `v8n-color-640` as it is.
- **Prediction:** the fine-tuned model finds 85 to 95% of the test targets and fires on 5 to
  20% of the test empty frames.
- **Working at close range means both:** 90% or more found AND 5% or fewer empty frames fired on.
- **If it finds under 60%:** training on this footage does not fix it; suspect the labels or
  the 640 input for big targets before anything else.
- **What a pass would NOT show:** the test flight is the same yard, same afternoon, same
  target, 20 minutes after the training flight, 3 to 9 m away, and its labels came from the
  same detector-proposal method. A pass means "it can learn our target here", not "it
  works". Nothing in this says anything about 10 m and beyond.

## RESULT (test split; `test_by_source.json`, `test_finetuned.json`; confidence 0.25, overlap 0.3)

| | Targets found (661) | Box overlap when found (median) | Empty frames fired on, 26 Nov 20:07 (2,233) | Empty frames fired on, 22 Nov dusk (866) |
|---|---|---|---|---|
| `v8n-color-640` as it was | 74% (489) | 0.61 | 59% (1,318) | 28% (246) |
| **Fine-tuned (`v8n-color-640-closerange-v1.pt`)** | **96.5% (638)** | 0.85 | **4.7% (106)** | 0.2% (2) |

Both flights' empty frames together: 108 of 3,099, 3.5%. By size: 535/557 at 64 to 128 px,
103/104 at 128 px and up. No extra boxes on the target frames. 40 epochs, about 20 minutes.

**Against what was written first.**
- Found 85 to 95%: slightly better (96.5%).
- Fires on 5 to 20% of empty frames: better (3.5%).
- **It passes the close-range bar** (90% found, 5% false), with the 20:07 flight alone at 4.7%,
  just inside.

**What it still fires on** (40 of the 108 viewed, `data/own_target/closerange_v1/false_fires_finetuned.jpg`):
mostly one thing, the crossarm and insulator of the power pole at the left edge of the picture,
over runs of consecutive frames; then cars on the road, a garage roof, tree branches. The 22
November training flights never look at that pole or the road from that side.

**What this does not show** (as written before training): same yard, same afternoon, same
target, 20 minutes after the training flight, 3 to 9 m away, labels from the same
detector-proposal method. It shows the network can learn our target here. It says nothing
about 10 m and beyond, another site, or other light. The weights file is on the laptop only
(`scripts/seeker/weights/nn_tier/`, not in git) and has not been converted for the Hailo.
