### 2026-11-14

Fourth flight of the target drone, 102 seconds in Position mode. Both predictions written beforehand held: roll wobble fell to under 2 deg/s, and height settled to within 9 cm after the first 35 seconds. It landed itself because the battery reached its low-voltage limit, which is the safety setting working. The faster logging gave the wobble a frequency for the first time: 23 times a second, in both roll and pitch, now larger in pitch because only roll had been turned down. The log also shows the drone hovering tilted about 3 degrees left and 4 nose-down in two flights running, which means its idea of level was off.

**So what:** Pitch gains turned down to match roll, and the level reference corrected from the hover data. Neither flown yet. The sideways drift the builder corrected by hand traces to the position estimate, and the compass disagreed with GPS by about 10 degrees at take-off: the compass needs recalibrating outdoors, away from metal.

*Evidence: runs/target_flight4_20261114/README.md + timeline_and_spectra.txt + terms_and_drift.txt; ADR-0138 addendum 11*

### 2026-11-14

Third flight of the target drone, two minutes, mostly in Position mode. The builder: much better, still not perfect. The log agrees. The fast bounce is gone. What is left: for the first 40 seconds the drone's height estimator believed it was sinking at about 0.4 m/s when the barometer and GPS both said it was not, so it held height about half a metre off; by a minute and a half it held to 0.13 m. And roll still wobbles about four times as much as pitch, which is the oscillation he can hear; it rang hard when he tugged the airframe by hand.

**So what:** Roll gains cut by a further 30% and fast logging switched on, so the next flight shows the wobble's real frequency. Nothing changed for height: the prediction is that a still hover tightens up after the first 40 seconds. Both predictions are written down before the flight.

*Evidence: runs/target_flight3_20261114/README.md + segment_analysis.txt + flight_timeline.txt; ADR-0138 addendum 10*

### 2026-10-21

Overnight demo-video directive executed end to end. Built the CINEMA pipeline (scripts/cinema/: fly -> export -> Blender re-render -> HUD video; README has the knobs) and flew six camera-in-the-loop Gazebo engagements at TARGET 12 m/s with a deliberately imperfect cue (2-3 m / 4-6 deg injected belief error, mover flies truth): one geometry-class reject (tail-chase start opens range past the ~12 m in-sim decode cliff and drops lock -- isim's decode model flattered it, Gazebo decided), then five full engagements, CPA 0.700 / 0.387 / 0.301 / 0.237 / 0.194 m -- four inside the 0.35 m contact radius. The video take (t6): gap-free camera lock from 7.7 m (+3.7 s after GO) to CPA at +8.0 s, 53 decodes consumed, CPA 0.194 m. The final video re-renders the logged 6-DoF poses in Blender (Cycles/CUDA, field + forest set, real tag texture) with a technical HUD (phase, INERTIAL-PREDICT vs CAMERA-TRACK, speeds, closing rate, range) and the REAL recorded seeker frames as picture-in-picture with offline re-detected tag corners.

**So what:** First demo asset where the camera correction is visibly load-bearing (the injected cue error would miss by metres; the camera closes it to 0.19 m) -- answers the stale-demo-assets question (#2) with an honest artifact, and the pipeline is config-driven so new videos are a parameter change. DEMO runs, not a gate: perfect-latch cue timing, windless, sim camera, 0.5 m sim tag; scope in each take's _meta.json.

*Evidence: runs/cinema_20261021/ (takes + README) - scripts/cinema/ - renders/t6 (local) - logs/cinema/t6_meta.json - video: runs/cinema_20261021/intercept_12ms.mp4*

### 2026-08-12

The contract now renders a SECOND view: a set of systems-engineering diagrams and traceability tables (MBSE), generated from the same JSON as the dashboard. Nothing on it is hand-drawn.

**So what:** The systems-engineering side of the project is now showable to an interviewer, and a model that disagrees with the build fails the test suite instead of quietly misleading the reader.

*Evidence: scripts/render_mbse.py · docs/mbse.html · scripts/run_tests.sh [3/4]*

### 2026-08-10

A correction on top of a correction. Tonight's headline was that the kill-radius scorer measured to the camera and that fixing it turned 0 of 16 flights into 12 of 16. That was WRONG, and it is now retracted. The '+0.208 m camera offset' it rested on was never a camera offset -- it came from subtracting a height-above-takeoff from a height-above-the-world, which measures the LANDING GEAR. The camera actually sits about 2 mm above the airframe centre.

**So what:** The real correction is small and sideways, not large and vertical: 3 of 16 becomes 5 of 16, from interpolating between samples. So nothing has reliably reached contact range yet -- the honest headline did not change. And the finding this briefly cast doubt on is confirmed: the interceptor flies about 0.37 m LOW, which is now essentially the whole miss, on a vehicle whose targeting math is 2-D horizontal by design.

*Evidence: scripts/rescore_cpa.py - docs/rescore_2026-08-10.md - 168 flights, 36,276 rows, 0 dropped*

### 2026-08-10

Three questions that had been sitting in the Waiting-on-You list are now answered, so the list is EMPTY for the first time. Retire the old demo videos. Regulatory and site: settled — the builder owns the ~50-acre site, so the FRIA-field question never applied. The second transmitter is NOT already ordered, so it becomes something to buy rather than something to check.

**So what:** The board stops asking. Five stale contract lines that still described the site as an open FAA/Remote-ID problem were rewritten to match the ruling, and two more demo cuts were retired than the question named — the honesty fix to the video generator landed 2026-07-25, so EVERY cut rendered on 07-07 carries the misleading 1.5 m caption, not just the two that were flagged.

*Evidence: docs/regulatory_site_capture.md - demo_out/retired_2026-08-10/README.md - ADR-0089 - build_demo.py fix 759e9b0*

### 2026-08-10

The evidence behind two finished bench steps was sitting on ONE microSD card. skr-07's soak results (96.6 / 38.2 / 6.09 fps) and skr-05's session meta (994 us applied exposure, spec met) are quoted all over this contract but had never been copied off the Pi. Both are now in the repo. The Pi's own checkout was also 16 days stale -- including the whole field-day scoring chain -- and carried 461 stray file copies from an old session.

**So what:** A dead SD card would have turned published numbers into unsourced claims. Every stray file was checked against the real repo before deletion, and the 445 MB training set was moved to the path the scripts read, not deleted. The Pi now matches the repo exactly. Camera calibration itself is still not done.

*Evidence: commits fc0f18b + 29ec8bc - runs/skr07_tagged - runs/skr05_smoke_session*

### 2026-07-26

The camera was only ever getting 30 frames a second because of a default nobody set -- not the sensor (capable of 143) and not the Pi (capable of 112). Lifting it gives 96.6 sustained, with a tag in every frame and no overheating.

**So what:** The interceptor burns about three times less distance while the camera locks on, and the finer decode setting is now affordable. This is the first bench number the $740 gate can legitimately use.

*Evidence: ADR-0090 - runs/skr07_tagged/qd2_uncapped - commit f3a9d5e*

### 2026-07-26

Threw away an aim-trim experiment: I ran heavy background work while a measured batch was flying, 3 of 8 flights failed to boot, and my own summary script averaged through the failures.

**So what:** Re-fly at idle with a load guard; the trim question is still open.

*Evidence: commit f49a03a*

### 2026-07-25

Found a scoring flaw that only hurts camera flights: they sometimes quit steering early (a false 'we passed it' trigger the dash-only flights can never fire).

**So what:** The camera-vs-dash verdicts stand, but the SIZE of the camera's deficit is unknown until this is redesigned — a simple threshold fix was measured and cannot work.

*Evidence: commit 8e8eba5 · flight_plan_candidates.md confound section*

### 2026-07-25

Flew the 10 mph test: the pre-programmed dash alone got 8/8 flights under 1 m (median 0.73 m). The camera arm did not beat its dash-only twin (2/8 vs a 6/8 bar). Nothing got inside 0.35 m.

**So what:** Sub-metre is real but it is ballistic — camera off. And sub-metre is still not a kill: 0/16 inside the ram radius.

*Evidence: commit df1b557 · logs/mc_fp_arm**


### 2026-07-25

Physical build started: target frame carbon, Pixhawk 6C Mini, and Pi 5 in hand; frame assembly begun (dry-fit only — no power until the smoke-stopper supplies arrive).

**So what:** The project is now physically moving, not just simulated.

*Evidence: commit e9857df · NEXT.md build note*

### 2026-07-25

Re-flew all camera-vs-dash tests on the repaired terminal (a bug had been freezing its steering). Verdict unchanged: the camera does not earn its handoff at 0, 5, or 15 degrees of aim error.

**So what:** The earlier conclusion survives on a terminal that provably steers — it was not an artifact of the frozen-steering bug.

*Evidence: commit 1b51fb4 · flight_plan_candidates.md re-fly table*

### 2026-07-25

Logged the big loophole in the ledger: the launch aim is computed from the target's exactly-known flight path — a perfect cue no real engagement would provide.

**So what:** Until the cue carries honest error, every 'dash beats camera' result describes a perfect-cue world, not the field.

*Evidence: commit 2a54362 · contradiction launch-aim-derived-from-ground-truth*

## 2026-07-26 (rotated out 2026-08-19)

- **text:** Found a second full-stop bug: on a camera dropout the coded dash re-issues a zero command, braking mid-terminal. Twin of the one fixed yesterday, still live.
- **so_what:** Some of the evidence that 'the camera makes it worse' is this bug, not the camera.
- **evidence:** deep targeting workflow


<!-- overflowed from project_state.json plain_log on 2026-08-29 -->

### 2026-07-26
We were measuring the miss from the camera lens, not the airframe centre -- and the criterion means centre to centre. Re-scored, the adopted setup already reaches contact range on 12 of 16 flights instead of 3.

**So what:** The 'we have never got close enough' headline was a ruler error, not a design failure.

*Evidence:* commit fcb2a0a

### 2026-07-26
My own fix to the miss ruler was wrong too: I corrected the camera's height but not the fact that it also sits forward of the drone's centre and swings as the drone pitches.

**So what:** How many flights actually reach contact range is genuinely unknown -- and the logs do not even record the pitch needed to work it out.

*Evidence:* instrument audit #7


<!-- overflowed from project_state.json plain_log on 2026-09-09 -->

### 2026-07-26
Bench hardware count corrected: the target's flight controller has NOT arrived, but the camera, GPS, cables, cards, tools and safety kit all have -- the contract had several of these still marked in transit.

**So what:** Every bench step is unblocked, so both bring-up gates can be closed now and the day the flight controller lands the only work left is building the target.

*Evidence:* builder at the bench 2026-07-26


<!-- overflowed from project_state.json plain_log on 2026-09-10 -->

### 2026-07-26
Adversarial review of every script run at the bench: 51 defects raised, 48 survived two independent skeptics. The props-off OFFBOARD gate could print PASS without testing anything -- its first setpoint came from a hallucinated detection on a frame with no target, and a single setpoint passed while the line above read 'mean cadence 0.0 Hz'.

**So what:** The gate built to retire the one link the sim never tested would have retired it untested. Now gated on measured cadence, span, gap, and proof that bytes came back over the wire.

*Evidence:* commit 1b89340

- **2026-08-19** — Publication sweep. The repo was de-cluttered for public view: the plaintext VM password line deleted, root files moved under docs/ and .claude/, the README repackaged around the results and the honesty machinery, and the retracted 12-of-16 kill-radius claim corrected on every surface that still carried it. CI had been red since 2026-08-11: the rescore gate test needs the machine-local flight archive and now says so as a named skip instead of failing. *So what:* The repo turned out to be ALREADY PUBLIC, so rotate the VM password first. MIT license: CONFIRMED by the builder 2026-08-19. Still yours: re-point the desktop launcher, merge the cleanup branch, set About/topics, re-shoot the GIF. (commits 7ea21c7, 5c40a96 - docs/publish_cleanup_work_order.md)

- **2026-08-29** — Wind gate flown for the first time. It found two defects in the measurement path before it could answer its own question, then answered it: Gazebo applies the wind force almost exactly (5.259 deg measured vs 5.262 deg derived) — our own driver was cancelling it, because the fix for an earlier bug clears the force on a different topic than it publishes it, with no ordering guarantee. *So what:* The wind arm is PARKED by builder ruling, but the answer is banked and the fix written down, so unparking costs a read rather than a re-derivation. A frozen-instrument bug nearly made the probe condemn working code. (ADR-0098; logs/wind_gate0_20260829T155141Z; logs/wrench_diag_20260829_partial)

- **2026-08-29** — Target flight controller brought up end to end over USB: ArduPilot flashed after a full chip erase, all 44 settings written AND read back to confirm they landed, and the board proved it writes a flight log we can pull off it without touching the SD card. Its own start-up banner names the same firmware build we flashed. *So what:* The first pass reported '23 of 23 written' and looked perfect -- four settings had not actually taken. Only reading them back caught it. The log still has no position track because no GPS is wired, so that gate stays open. (runs/tgt02_bench/summary.json; commit d191d50)

- **2026-09-09** — The builder asked why a late camera adjustment cannot save a slightly-off aim, since he has watched exactly that happen on video. Checked it properly. He is right that nothing in the physics forbids it, and the reason it has never happened here is that the camera terminal has no up-and-down steering at all: it holds a preset height and throws away the target's measured elevation on every single frame. *So what:* The miss we cannot close is 0.37 m vertical against 0.17 m sideways, so the guidance is blind to about 82% of it, and closing the vertical part alone would already be inside the 0.35 m contact radius. A vertical channel was DECIDED in ADR-0085 and never written; it is not in this contract or the queue. So 'the camera does not beat a well-aimed dash' describes the arms we flew, not what a camera can do. (contradiction terminal-vertical-channel-decided-not-built; docs/vertical_channel_analysis.md)

- **2026-09-10** — Measured two things the project had been assuming. The vehicle is off-altitude at the closest point on every single one of the 24 flights whose per-tick data is in the repo, and most of that is altitude it loses or gains during the sprint itself. And the sprint closes on the target at about 17.6 m/s while the purchase gate for the airframe assumes 9. *So what:* The up-and-down error is made during the sprint, so it has to be fixed there -- which is now built and switched off, waiting on a number measured from the right set of flights. The camera terminal has almost no time to fix anything on the AprilTag setup, so my previous answer that it had plenty was wrong and is corrected. And the airframe gate looks about twice as optimistic as it should be, which is worth checking before spending. (ADR-0099; scripts/forensics/{vertical_miss_anatomy,handoff_closing_speed}.py; docs/vertical_channel_prereg.md)

- **2026-09-10** — My own instrument was wrong and it flipped a conclusion. The '+0.320 m of dash altitude drift, 66% of the vertical miss, the error is delivered by the dash' finding was measured against a baseline that included the TAKEOFF -- and altitude reads zero on the ground, so most of that number was the vehicle leaving the pad. Measured properly the dash drifts -0.019 m: essentially nothing. The vertical error is 23% a datum mismatch that exists before the dash starts, 10% dash, and 66% accumulated after the camera takes over. The altitude trim I built last turn addresses the 10%. Also found: a quarter of the post-handoff term is the camera swinging on its boom, not the aircraft moving, and the terminal throws away its altitude hold whenever the camera blinks. That last one is a real bug, fixed behind a default-off flag -- but I cannot claim it explains the miss, because the same code also slams the horizontal from 16 m/s to a dead stop on exactly the same ticks, and the flights that kept their altitude hold climbed anyway. *So what:* The dash altitude trim is a 10% lever, not the fix. The cheapest win is the datum mismatch: 23% of the vertical error exists before the vehicle moves and a one-line scenario change removes it. Nothing flew; no simulator ran this session. (scripts/forensics/vertical_miss_anatomy.py (19 self-tests, mutation-verified); ADR-0099 second addendum; docs/vertical_channel_prereg.md section 8)

<!-- overflow archived 2026-09-21 (12-entry cap) -->

## 2026-09-16

First session back on the simulator machine since the cloud sessions. Pulled their 17 commits, ran the full test suite here (974 passed), and flew two real sim flights. The flight log now records the vehicle's own tilt (pitch and roll) on every tick -- it never did before -- and the first flights show it working: level in hover, nose-down in the chase, nose-up when braking. The classic moving-target gate still passes (pro-nav 0.38 m vs pursuit 2.09 m).

**So what:** Those two flights measured directly what the cloud session could only infer. Before the chase even starts, the camera is hovering 0.16-0.20 m ABOVE the target's centre, and at closest approach the vertical miss was 0.20 m -- the same offset, carried the whole way. So the 'two height references that were never lined up' finding is real, on n=2 flights of the tag scenario. The hover itself holds height to about 2 cm, not the 9 cm suspected. And the purchase-gate speed alarm did not reproduce here: coded-dash flights close at 8.98 m/s against the gate's 9.0 -- though that pools several speeds, and the real vehicle's sprint speed is still unmeasured.

Evidence: logs/m4_intercept_pursuit_20260917T032525Z.csv + logs/m4_intercept_pronav_20260917T032639Z.csv (check_m4 PASS) - commit ef9e919 - docs/next.md items 3 and 5

## 2026-09-11

Read a 2025 IEEE paper (arXiv:2409.17497) that intercepts flying targets by steering on the CAMERA IMAGE directly instead of first working out where the target is in 3-D. That made me check our own range channel, and it is worse than I thought: out to 8 m the seeker's range is within 3% of truth, but it over-reads by about 30% around 8-12 m and past 18 m it reports roughly a THIRD of the true distance (n=64 ticks, so this one is properly powered). Our plan has been to acquire the target FARTHER away, because correction room grows with the square of the time left -- but that is exactly where this channel is worst, and pro-nav's steering command scales with range, so it would be under-commanded by the same factor.

**So what:** The plan and the sensor pull against each other, which nobody had noticed. An image-space law needs range only as a gain, not as an aim point, so it is worth TRYING -- and cheaply, because the guidance layer is already handed the raw pixel box and does the 3-D conversion internally. Nothing has been built or flown.

Evidence: scripts/forensics/range_channel_horizon.py (11 self-tests, 4 mutant classes verified); arXiv:2409.17497 Yan et al., IEEE T-IE 72(11) 2025

- **2026-09-16** — Pre-registered and flew the height fix on the adopted sprint-only setup: 32 flights, two fresh seeds, each flight paired with a twin that differs only in flying height. Inside touching distance went from 2 of 16 to 13 of 16. Before flying, caught that one of our own documents had the direction backwards (it said the vehicle passes below the target; the logs say above) -- a fix built from that sentence would have doubled the error. *So what:* This is the first time most flights meet the project's own kill distance -- but it is a best case, not a kill claim: the camera is off, and the sim knows the target's path and height exactly. A real target's height is a guess, and the camera terminal still cannot steer up or down, so that guess would go straight into the miss. Also done today: Pixhawk GPS + compass verified on the bench, Pi moved to the new Wi-Fi, test suite fixed to run the same everywhere. (ADR-0100 - docs/vertical_channel_prereg.md section 9 - commits 0ee0ea5, 6f29182)

- **2026-09-17** Overnight, on the two defects that made every camera-vs-sprint comparison unquotable. (1) After the sprint, a brief camera dropout made the vehicle command a full stop while closing at ~13 m/s -- a one-line bug, now fixed, with a new automatic check that finds it in the old logs and finds zero cases in 64 new flights. (2) The 'we have passed it' quit trigger fired early on about a third of slow camera flights. The fix the plan had lined up (ignore the trigger beyond 5 m measured range) failed its own offline check when I re-ran it independently, because the measured range is the broken quantity. The plan's fallback -- you cannot have passed a target you have not flown far enough to reach -- cut early quits from 5 of 16 to 1 of 16, and 4 of 8 to 0 of 8 on a second seed.
  evidence: docs/scoring_fix_plan.md 5b-5c - scripts/forensics/breakoff_gate_replay.py - commits d95c787, 3e1a475, c75bfb8

- **2026-09-17** Used the new tilt logging to ask why the camera never finds the target in flight. Answer: it is almost never shown it. The vehicle tips ~43 degrees nose-down to sprint, so the target sits above the top of the picture; and because it aims AHEAD of a crossing target, the target is 40-75 degrees off to the side of where the nose points. At 8-22 m the target was in the middle of the picture on 0 of 858 frames. Built and flew two fixes -- turn the nose toward where the target is predicted to be, and tilt the camera up 25 degrees -- plus a step the sim had always skipped (point the nose before launching). Result: target in the middle of the picture on 99% of frames, and the seeker really recognised it on 81% of them. Recognition was never the problem.
  so_what: Then the bad news, and it is the most important result of the night: with the camera finally seeing the target, the intercept got 2 to 5 times WORSE (3.3-3.6 m against 0.60 m for the sprint alone). The camera takes over in the first instant, before the vehicle has sprinted, and its steering was designed for a slower target and a takeover in the last few metres -- its sideways authority is capped at 8 m/s against a target crossing at 9. For the whole project the camera looked 'about as good as the sprint' only because it was blind until the last 0.2 seconds. The terminal guidance needs a redesign; that is a decision for you, queued below.
  evidence: docs/pointing_prereg.md - scripts/forensics/inframe_attribution.py - commits 3ec9ef5, 58ede84, dc6ebc2, e44770f

### 2026-09-17

Builder ruling: build an entirely new simulator. He is not satisfied with the diagnostics or the results of the Gazebo loop, the real system is an AprilTag and a Raspberry Pi, and the vehicle must intercept even if the sprint is poor or the target is at a different height. The earlier 'no simulator change' decision (ADR-0072) is reversed. His other open questions are settled by my recommendations.

**So what:** The new simulator is a fast one with no Gazebo in the loop: it runs the actual flight code against a camera-and-tag model built from our bench measurements, thousands of runs a minute, and explains every miss. It has to reproduce last night's numbers -- including the camera's failure -- before anyone trusts it. Gazebo stays only as a final cross-check.

**Evidence:** docs/new_sim_plan.md - ADR-0102

- **2026-09-17** — New simulator built in a day by worker agents plus the head: vehicle model fitted to 345 of last night's flights, a camera-and-AprilTag model from the Pi bench numbers, an adapter that drives the unmodified flight code, and a Monte-Carlo runner. Replaying last night's sprint commands through it gives the same misses as Gazebo (aim-tolerance curve 1.03/0.68/0.43/0.31/0.43/0.73/1.27 m against 1.20/0.71/0.40/0.24/0.42/0.74/1.34 m measured; height error passes straight through, +0.42 m against +0.39 m).
  so_what: It found two things on the way. The replay tool had a timing bug (now fixed) that would have hidden everything. And the Gazebo vehicle slides about half a metre sideways during the hard acceleration -- which is why last night's best aim was 5 degrees off-centre. One number in the model was tuned to that curve; six other arms it never saw still match. The baseline sweep says today's flight code passes almost nowhere, so the terminal is the work.
  evidence: commit 8dc72c1 - isim/replay_a0.py - docs/new_sim_plan.md

- **2026-09-17** — In the new simulator the fly-by concept was shown to be the limit, not the steering law: a purpose-built tag terminal scored the same as the old one, because a 0.30 m tag is readable for only ~0.6 s at 19 m/s closing. A slow-arrival pursuit concept (match the target's speed, close at a few m/s) went from 0% to 55-71% inside 0.35 m over three worker rounds; each round's gain came from a bug the new per-miss diagnostics exposed (run scored at the wrong moment, estimator seeded from noise, detection paired with the wrong instant of attitude).
  so_what: A bad sprint stops mattering (30 degrees of aim error: 53% vs 0%). Height offsets and the last second, when the tag leaves the picture, are what is left. A longer lens made it worse, not better, at this geometry. If pursuit reaches 90% it changes the flight profile and tag placement, which is the builder's call.
  evidence: isim/concepts.py - isim/specs/ - docs/new_sim_plan.md

## 2026-09-17 (archived from plain_log 2026-09-23 night, cap-12 overflow)

The pursuit prototype went from 55-71% to 92-98% inside 0.35 m from one fix: a tag detection says where the target WAS when the frame was taken (45 ms earlier), and the filter was treating it as now, so the estimate trailed a 9 m/s target by 0.4 m. A per-tick estimator trace (the diagnostics the new simulator was built for) showed the constant lag in one look, after a worker's six tuning ideas had all come back null.

**So what:** A bad sprint and a target at a different height now mostly do not matter in the simulator. It is written up as a proposal (ADR-0103) because it changes the flight profile, the flight code's breakoff logic and where the tag goes. The simulator's own-state is perfect, so treat the numbers as best-case until noise is added and Gazebo agrees.

**Evidence:** commit 'isim pursuit: delayed-measurement Kalman update' - ADR-0103

## 2026-09-17 (archived from plain_log 2026-09-24, cap-12 overflow)

Tried to break the pursuit result on purpose. With perfect self-knowledge it scored 92-98% inside 0.35 m; adding realistic errors took it to 49% (tag facing camera) and 68% (rear tag), and to 22-26% at double the errors. One at a time: frame-timestamp error 68/88%, attitude error 76/90%, position drift 81/95%, worse tag decoding 77/98%, velocity error no cost. A weaving target: 45% and 22%.

**So what:** The 92-98% was a best case and is labelled as one. The two things that matter most are measurable on the bench: how accurately the Pi timestamps a frame against the flight controller's clock, and attitude accuracy. Both also have software answers that are next in the simulator.

**Evidence:** isim/ownstate.py - isim/specs/pursuit_hardening_v5.md - ADR-0103

## 2026-09-17 (archived from plain_log 2026-09-24, cap-12 overflow)

Built the hybrid in the simulator as ruled and measured it against the other two on the same 6,600 runs. The opening sprint almost never touches a 9 m/s crossing target (first-pass contact 0-2%) and costs position: at the moment it turns around it is about 10.6 m from the target where the slow arrival is already at 5.6 m. Hybrid only wins against slow targets (80-84% at hover).

**So what:** The slow arrival already contains a fast leg -- it flies at up to 16 m/s to get behind the target. The part that does not pay is aiming that fast leg ACROSS the target's path. Bench this week: Kakute log card cleared (488 logs), Pi frame timing measured (14 ms, 0.6 ms jitter), TV calibration tool ready, lens corrected to 118 degrees from the order log.

**Evidence:** isim/specs/hybrid_v7.md - isim/concepts.py - runs/frame_timing/ - scripts/bench/

## 2026-09-17 (archived from plain_log 2026-09-24, cap-12 overflow)

Builder ruled pursuit alone ("chase only"), dropping the sprint-and-fly-by hybrid ADR-0103 had measured as worse (46% vs pursuit's 82% inside 0.35 m, all realistic errors on). Ported the pursuit concept out of the isim prototype into the actual flight code that will fly (flight/pursuit_terminal.py, a relative-state Kalman filter reusing the tag terminal's camera geometry, not its differently-tuned filter), wired it into the isim adapter, and ran it end-to-end through the real state machine -- it acquires, tracks, and closes range on a moving target. Also added a pursuit_mode flag so the existing past-CPA fly-by breakoff, tuned for a fast crossing dash, does not falsely abort pursuit's slow speed-matching approach.

**So what:** The concept is no longer isim-only prototype code; it is unit-tested (10 tests), no-cheat-audited, and validated running through the code path that actually flies. NOT done: the CLI wiring for real hardware (--terminal pursuit needs the dash-endpoint kinematics to seed the pre-flight belief, deferred rather than rushed into the hardware entrypoint) and the A0-style numeric parity check against ADR-0103's own isim numbers. Also: a builder question about safeguard flags being caused by dense project docs was audited (docs/decisions.md was 118 ADRs/93.5k words, now split/archived) but a docs-free opus5-worker subagent still hard-failed right after, so the fix is good hygiene, not a fix for the flagging.

**Evidence:** flight/pursuit_terminal.py; flight/tests/test_pursuit_terminal.py; isim/tests/test_pursuit_terminal_isim.py; ADR-0103, ADR-0104; docs/pursuit_port_2026-09-17.md; docs/doc_hygiene_2026-09-17.md

## 2026-09-21 (archived from plain_log 2026-10-02, cap-12 overflow)

Chase only is now flyable from the real CLI: --terminal pursuit selects the ported pursuit terminal and the GO trigger enters the engagement directly (the old sprint's acquire gate can never fire for a chase that starts before the camera sees anything). The pre-launch aim belief comes from the same latched cue constants the dash aim already used -- audit green, 406 tests passed. Still open: the 2 s lost-target abort fires before pursuit's own 3 s recovery can act (needs a ruling), and the isim parity run (work item 4). ADR-0105. Same session: the Pi pulled the new code over the network and ran the chase-only dry run on its own CPU (audit and dry-run both pass there), and the Pixhawk got a proper read-back check -- a new PX4-safe verifier found the safety-switch parameter added to the pack in July had NEVER landed on the board (it still read the factory bypass value); written, rebooted, re-verified 10 of 10.

**So what:** The ruled engagement concept can now actually be flown/configured on hardware, not just in the prototype sim; the lost-target-timer ruling and the parity run are the remaining gates before it is trusted.

**Evidence:** flight/tests/test_terminal_cli.py (7 tests); flight+isim 406 passed; real_flight.py --audit PASS; ADR-0105; configs/px4_6cmini/verify_params.py (COM5, 2 passes across a reboot); Pi at 547042b

## 2026-09-21 (archived from plain_log 2026-10-04, cap-12 overflow)

Parity check on the ported terminal (isim, 400 paired runs, clean conditions): the prototype meets the 0.35 m bar on every run; the flight-code port on 24% or fewer. A pre-registered A/B on the first suspect (the 2 s abort timer vs the guidance's 3 s recovery) came back NULL -- lengthening or disabling the timer changes nothing, verified with the override proven live in the state machine. The difference sits in the first-pass close (prototype ~0.12 m median, port 0.4-0.9 m); latency-constant mismatch checked and ruled out in the mean. Also measured the builder's perpendicular two-tag mount idea (rear + side tag, pre-registered, all errors on): it is a TRADE -- worse at 0-20 degrees of aim error (the side tag is nearly edge-on astern and its foreshortened width feeds bad range fixes), better only at 30 degrees (44% -> 56% touching). Suggestive at n=50, not decisive; the 30-degree win also leans on the unvalidated oblique-decode model. Altitude-error sweep on the same concept (builder question): flat within noise from 2 m below to 2 m above the guess (74-88% touching), cliff only at 3 m above (42%) -- against the retired sprint's ±0.1 m budget, an order-of-magnitude-plus wider band.

**So what:** The port needs a per-tick trace comparison before it is trusted -- the leading candidate is attitude-at-capture handling. Do not spend a ruling on the abort timer; it is exonerated. Built and measured by a Fable 5 worker, the first to complete here since 2026-09-10.

**Evidence:** isim/specs/parity_flightcode_2026-09-21.md; commit 3a27a58; docs/subagent_safeguard_log.md; isim/specs/dualtag_perpendicular_2026-09-21.md; isim/specs/alt_sensitivity_2026-09-21.md

## 2026-09-22

Field-readiness push, all flight hardware on the bench; all three parallel builds LANDED. (1) The pursuit-port parity gap CLOSED -- a registered tick-by-tick trace found four coupled defects (KF covariance Jacobian, capture-instant attitude, yaw seed, slant under-range); the fixed port went 24% to 100% inside 0.35 m nominal, median 0.068 m, verified independently. (2) The GPS cue relay was designed, built off real bench GPS data, and wired into the flight CLI (--cue-json, fail-closed): serves chase-only (8-13 deg worst-credible vs 10-30 deg tolerance), never the sprint. (3) Miss-abort safety: passage window ported, SAFE now offers hover / land / return-home, and a pursuit miss aborts straight to SAFE. Bench: the real Pi-to-Pixhawk link measured live confirms the failsafe staleness sizing. Full offline suite ALL GREEN (dev machine). Builder ruled same day (ADR-0107): a missed engagement HOVERS in place for the operator (re-approach deferred as a future feature); system-health aborts still land. Late addition (builder ask, built on the Fable 5 lane -- its first clean build here since 2026-09-10): the cue fitter now handles a TURNING target, proving a turn from the GPS's own per-sample velocities (4-sigma test) and extrapolating along the arc with hard refuse-don't-guess caps; velocity-at-latch on a turning target improved 2.8x.

**So what:** The ruled chase-only design is no longer the weaker twin of its prototype, a miss now has a defined safe ending, and the launch cue has honest piping with a measured error budget instead of a hand-typed perfect number. Two rulings queued: the slant under-range geometry also ships in the older stock seeker paths, and whether the vehicle may re-approach after a missed first pass.

**Evidence:** isim/specs/parity_trace_2026-09-22.md - docs/cue_relay_plan.md - cue decision record (contract launch_aim) - logs/bench_telem2_cadence_20260922.json - commits 8a5886c, fa54d7d, 3d1a5e4, 9efbc84, ADR-0107, 18482cf, 35b1f88

## 2026-09-22

LinkedIn media pack built for the builder's project post: five figures (robustness grid, miss CDF, engagement anatomy from the parity trace, and two MBSE views) generated from a fresh n=50-per-cell re-run of the registered parity grid that reproduced the adopted numbers exactly; copy drafted and red-teamed by a Fable reviewer against the repo (docs/linkedin_copy_draft.md). Housekeeping finding: the published MBSE Artifact had been stale since 2026-08-12 while the dashboard stayed current -- republished to today's render the same turn. Also flew a fresh M4-class pro-nav flight on the tag world for the post's video (closest approach 0.413 m, clean, gate criterion <1 m) and cut a 24 s honesty-labeled clip from its live onboard-camera capture (SIMULATION tag on every frame, retiming disclosed, no contact claim -- 0.413 m does not clear the 0.35 m ram bar).

**So what:** The project can now be shown publicly with figures whose every number reproduces from a logged run, and the published systems model matches the build again. Nothing here changes any capability claim.

**Evidence:** logs/linkedin_media_20260922/ - docs/images/linkedin/ - scripts/linkedin_media_figures.py - logs/m4_intercept_pronav_20260923T025539Z.csv - scripts/video/linkedin_hero_cut.py

## 2026-09-23

Recruiter-readiness + validation push, all lanes. (1) Opus 5.5 tested the day it appeared: three clean defense-framed passes on this repo (a guidance-math analysis, the cross-check harness build, the README audit) -- a working high-capability subagent lane again, logged in docs/subagent_safeguard_log.md. (2) 68 superseded files consolidated to retired/ (S2 ground-stereo, T25 demo pipeline, old forensics, tilt/track harnesses, closed planning docs) off a 248-file reference-topology inventory; suite green after. (3) README rebuilt: chase-only framing, status box, intercept GIF above the fold, honest seeker story, fresh screenshots; stale GitHub board snapshot (43 days) refetched. (4) The pre-registered Gazebo cross-check of the pursuit port flew n=8 with real camera-in-the-loop: shakedown caught parity defect #5 (Phase A yawed at the rendezvous point, freezing the camera off-target when station-keeping -- the prototype yaws at the believed target; fixed, regression-pinned, and the fix closed the isim aim20 cell 70%->100%), then the scored flights FAILED the registered bar: camera-driven chase confirmed, CPA 0.55-2.33 m, median 1.51 m vs 0.122 m predicted. (5) Speed work for the video: ladder scouting on the tag scenario (n=1 leads, not verdicts) read 3 m/s -> 0.238 m clean, 4 m/s -> 0.961 m, 6 m/s -> 5.29 m miss; one flight of the ADOPTED 16 m/s open-loop sprint config vs the 9 m/s line-9 crosser scored CPA 0.334 m (inside the contact bar; single flight, best-case givens). A 35 s two-act video was cut from the live onboard captures with honest labels. (6) Fast-intercept limits identified with data (docs/fast_intercept_limits.md): the chase's speed ceiling is OVERTAKE MARGIN (raising the configured v_max 16->20 takes a 15 m/s target from 0% to 100% inside 0.35 m in isim); the classic tag terminal is capped by its July-era 3/3/4 m/s command envelope (raising it took the 4 m/s scout from 0.96 to 0.14 m) and above ~4 m/s by the standing-start geometry itself (the running-start lesson re-derived); and a narrower-FoV/higher-res second camera does NOT help the terminal -- an fx sweep with the honest walkout+blur model made the chase monotonically WORSE (118 deg 100% -> 45 deg 24%), re-confirming the ADR-0024 narrow-lens rejection in the chase regime. Opus 5.5 logged its first bounce (3 passes, 1 [general_harms] fail) -- usable, not uniform. Both stranded remote branches merged under builder authority and deleted.

## 2026-09-23

Adaptive speed governor built and A/B'd in answer to the builder's ask (speed from target speed, phase, lock quality). Cap sizing -- believed target speed plus a 6 m/s overtake margin, clamped 8..24 -- matches a flat raised cap on every cell and takes the cells the legacy 16 m/s cap loses (15 m/s target: 54 to 100 percent contact; 18 m/s: 0 to 78). The lock-quality lever (slow down when decodes go stale) was REJECTED: null on aim-error cells and a 12-14 point cost at 18 m/s -- slowing keeps the tag small, which keeps the decodes sparse.

**So what:** The chase concept now has a recommended config that scales to fast targets without an operator-picked cap (ADR-0108). Still isim-only and NOT the flying default: the Gazebo transfer gap stays the blocker, and speeds past ~16-18 m/s extrapolate the vehicle fit.

**Evidence:** docs/adaptive_speed_prereg.md (registered A/B + 3 amendments, n=50 paired/cell); scripts/adaptive_speed_ab.py; ADR-0108

## 2026-09-23

The Tier-2 interceptor airframe order is IN — placed by the builder 2026-09-22, ahead of the tripod money gate (his call, logged ADR-0109): Source One V6 frame, Skystars 60A ESC, five ECOII motors (arrive ~Oct 5–15), RP3 receiver, Matek 12S-Pro BEC, a replacement PM02, the second Pocket TX (closing the ADR-0089 question), 16 props, two lost-model buzzers, a LiPo bag and zip ties.

**So what:** Every powered part of the interceptor is now in hand or on order. What is still missing for a full intercept is small and mostly print/bench work: the flight controller's ULog memory card (no card = no scored flight), Pi-mount standoffs, the thrust rig, three prints (camera mount, checkerboard, tag placard), the field kit (power bank, tripod, cones, +2 battery packs) and kill-attempt spares. Two bench checks before trusting the new parts: the BEC's 5 V tap must really give 5.2 V under Pi load, and both transmitters need Model Match set up.

**Evidence:** order screenshots (builder, 2026-09-23) - ADR-0109 - docs/hardware_order_list.md §0d

## 2026-09-23 (archived from plain_log 2026-10-17, cap-12 overflow)

Builder-directed refinement day, four parallel lanes. (1) The keep-in-frame climb assist he asked for was built, pre-registered, and honestly NULLED -- at +3 m of height error the tag almost never decodes, so a camera-triggered climb cannot fire; the follow-up attribution put numbers on it (41% of blind frames off the frame top, 35% too small) and surfaced a measured regression for the obvious alternative (Phase-A vertical sweep) that had been hiding in code comments -- both now graveyarded properly. (2) His wind question is answered with code receipts and a registered sweep: the chase corrects wind by feedback (within 6 points of no-wind up to 4.5 m/s); the unmeasured drag table only ever fed the retired sprint's aim solve; what wind costs is decode loss from leaning (8 m/s head: -14 pts). (3) The Gazebo 12x transfer gap is ATTRIBUTED: sim plant ~2x too fast, a 15-25% box-width range bias (the detector's pose range is clean), and a half-rate detect gate; latency and no-re-approach exonerated; evidence-based fixes + re-prediction in flight. (4) The MBSE model gained the week's corrective subsystems, and its open-items view was found rendering every open contradiction as a BLANK row -- fixed fail-loud.

**So what:** Three registered predictions, two nulls, zero spin -- and by end of day the fix list was built, verified, and FLOWN: the re-fly came back NULL-with-instruments-green (chase tightened 1.510 -> 0.967 m median; range bias and cadence fixed as attributed; bar not met). The remaining risk is named: the pursuit law's braking behavior on the real-speed plant, plus the +3 m height cliff already answered by the +10 deg bracket recommendation.

**Evidence:** isim/specs/{xcheck_tick_trace,keepframe_prereg,wind_chase_prereg}_2026-09-23.md - commits 23aba0b, aa47972, 0d28538, 226100f - ADR-0110/0111

## 2026-09-23 (archived from plain_log 2026-10-17, cap-12 overflow)

Overnight (builder asleep, directive: 'make the sim's AprilTag true enough to real life -- tilt, pitch, shake, glare'). Built tag realism v1 into the fast sim: the target now derives a real quad attitude from its trajectory (nose-down cruise pitch, banked turns) with the tag bolted to its body, plus attitude wobble, camera-vibration blur, and sun-geometry glare -- all default-off and byte-identical, every constant graded estimate. Flew the registered ladder (n=50), a disjoint-seed confirmation (n=150), a mechanism probe, and a registered canted-mount A/B (n=100). Nominal chase: realism is an honest NULL (90 -> 87-91% touching). The real finding: the +10 deg camera bracket's height-error win collapses under a body-coupled tag (+21 -> +2..+14 points), because the pitched target tilts its rear tag face up-and-back and close-in decodes halve; canting the placard 12 deg DOWN (a print-time choice on our own mount, index disc records it) recovers the cell to 60/64% and restores the bracket's +20 margin.

**So what:** The builder's suspicion was half right: the tag model WAS hiding a real effect -- not in the flying nominal numbers, but in the pending bracket ruling. That ruling is now 'bracket + canted placard as a pair'. No guidance change was warranted (registered criterion: the deficit was geometric, fixed at the mount). All numbers isim-tier; Gazebo/bench rung and the measured real cruise pitch come next.

**Evidence:** ADR-0114 - isim/specs/tag_realism_v1.md SS F/G - logs/tag_realism_20260923/{ladder_v1,confirm_n150,mech_probe,cant_ab}.txt - commit 7546c12

## 2026-09-24 (archived from plain_log 2026-10-17, cap-12 overflow)

Overnight part 2: the contract's named next item (braking/approach shaping vs the honest ENGAGE plant) ran as two registered rounds plus a per-run trace. A stopping-distance cap on the chase's relative command -- sized from the fitted 5.9 m/s2 braking authority -- was built default-off and swept 6,100 runs across both vehicle fits and the new realistic-tag rungs. It confirms the Gazebo re-fly's residual: braking the approach takes honest-plant nominal contact 62 to 98 percent and halves arrival speed. But it costs 12-28 points on the target-3-m-above cell, and the trace attributed WHY: slowing the horizontal de-synchronizes the vertical intercept -- the climb reaches target altitude early and overshoots 0.2-0.7 m while the braked closure is still coming, so CPA lands just over the bar. Under the registered no-regression rule nothing is adopted; the code sits in-tree, off, fully pinned.

**So what:** The diagnosis is complete on both sides: the pursuit law arrives too hot for the real airframe (worth ~35 points at nominal), and the fix's one side effect is a now-understood vertical timing problem, not a mystery. The trade -- adopt the cap for Gazebo re-fly #3, first add a registered vertical-arrival-sync term, or stop here -- is queued for the builder with the attribution attached.

**Evidence:** ADR-0115 - isim/specs/brake_shaping_prereg_2026-09-24.md (both registrations + tables) - logs/brake_shaping_20260924/

- **2026-09-23** (rolled out 2026-10-14): Recruiter-readiness + validation push, all lanes. (1) Opus 5.5 tested the day it appeared: three clean defense-framed passes on this repo (a guidance-math analysis, the cross-check harness build, the README audit) -- a working high-capability subagent lane again, logged in docs/subagent_safeguard_log.md. (2) 68 superseded files consolidated to retired/ (S2 ground-stereo, T25 demo pipeline, old forensics, tilt/track harnesses, closed planning docs) off a 248-file reference-topology inventory; suite green after. (3) README rebuilt: chase-only framing, status box, intercept GIF above the fold, honest seeker story, fresh screenshots; stale GitHub board snapshot (43 days) refetched. (4) The pre-registered Gazebo cross-check of the pursuit port flew n=8 with real camera-in-the-loop: shakedown caught parity defect #5 (Phase A yawed at the rendezvous point, freezing the camera off-target when station-keeping -- the prototype yaws at the believed target; fixed, regression-pinned, and the fix closed the isim aim20 cell 70%->100%), then the scored flights FAILED the registered bar: camera-driven chase confirmed, CPA 0.55-2.33 m, median 1.51 m vs 0.122 m predicted. (5) Speed work for the video: ladder scouting on the tag scenario (n=1 leads, not verdicts) read 3 m/s -> 0.238 m clean, 4 m/s -> 0.961 m, 6 m/s -> 5.29 m miss; one flight of the ADOPTED 16 m/s open-loop sprint config vs the 9 m/s line-9 crosser scored CPA 0.334 m (inside the contact bar; single flight, best-case givens). A 35 s two-act video was cut from the live onboard captures with honest labels. (6) Fast-intercept limits identified with data (docs/fast_intercept_limits.md): the chase's speed ceiling is OVERTAKE MARGIN (raising the configured v_max 16->20 takes a 15 m/s target from 0% to 100% inside 0.35 m in isim); the classic tag terminal is capped by its July-era 3/3/4 m/s command envelope (raising it took the 4 m/s scout from 0.96 to 0.14 m) and above ~4 m/s by the standing-start geometry itself (the running-start lesson re-derived); and a narrower-FoV/higher-res second camera does NOT help the terminal -- an fx sweep with the honest walkout+blur model made the chase monotonically WORSE (118 deg 100% -> 45 deg 24%), re-confirming the ADR-0024 narrow-lens rejection in the chase regime. Opus 5.5 logged its first bounce (3 passes, 1 [general_harms] fail) -- usable, not uniform. Both stranded remote branches merged under builder authority and deleted.

## 2026-09-24 (archived from plain_log 2026-10-17, cap-12 overflow)

Midday: both morning rulings executed end-to-end. The bracket+cant pair is in the build spec. The brake thread ran its ruled sync round (fixed the traced overshoot, exposed a second decode-starvation class, stopped per its rule), the builder then ruled 'fly the brake package in Gazebo', and re-fly #3 flew as registered: median 0.928 m vs 0.967 -- a registered NULL -- but with the first two sub-0.35 m contact-range flights this cross-check has ever produced. The decisive instrument finding: the brake was provably on yet endgame closing speed did not move, because the Kalman filter's range estimate collapses by ~2.6 m in the final two seconds (measurements clean at capture; the error is coast/extrapolation). Three campaigns in: 1.510 -> 0.967 -> 0.928 m, every registered fix landing as attributed.

**So what:** The transfer gap has now been chased out of the measurement channel, the cadence, the plant fit and the approach speed -- the endgame estimator is the last suspect standing, with a measured -2.6 m signature isim structurally under-models. Next unit of work is a registered estimator diagnosis, not tuning and not another Gazebo campaign.

**Evidence:** ADR-0116 - docs/xcheck_gazebo_pursuit_prereg3.md - logs/xcheck_gz_20260924_brake/

## 2026-09-24 (archived from plain_log 2026-10-17, cap-12 overflow)

Afternoon: the registered estimator diagnosis found the campaign misses' real cause -- a two-line wiring defect in the real flight driver. It subscribed to the EKF velocity but kept only the speed scalar, so the chase's Kalman filter ran on the last COMMANDED velocity (3.6-4.2 m/s off) in all 16 prior flights; the filter absorbed the bias, the range estimate collapsed ~2.6 m in the final coast, steering froze at ~3 m, and the brake cap read the same wrong vector. Fixed (ADR-0117), re-fly #4 registered and flown: median CPA 0.343 m, 8/8 inside 1 m, 4/8 inside the 0.35 m contact envelope, zero aborts -- the registered bar PASSES for the first time across four campaigns (1.51 -> 0.97 -> 0.93 -> 0.34).

**So what:** The camera-driven chase now meets its own bar in the full-physics sim, and the defect it took four campaigns to find would have flown on the real aircraft -- the cross-check loop just paid for itself. Two rulings reopen (default swap; brake, whose earlier verdicts are void), and the honest caveats stand: perfect cue, windless, upright tag, sim camera.

**Evidence:** ADR-0117 (+addendum) - docs/xcheck_gazebo_pursuit_prereg4.md - logs/xcheck_gz_20260924_velfix/ - logs/endgame_diag_20260924/

## 2026-10-02

The hardware now has a systems model: every part actually in the build -- target, interceptor, tripod seeker rig, ground gear -- is written as a SysML v2 text model (docs/sysml/) and drawn as power, data and mechanical wiring diagrams on the MBSE sheet (view 8). The OMG reference SysML v2 tool reads all seven files with zero errors. Each wire says whether it is planned, made, or proven by a named build step: 17 of 60 are proven. Same day, builder ask: the diagrams are now TAPPABLE -- a wiring-editor page queues connection / state / build-status changes from a phone, type-checked in the browser, applied to the model only by a Claude session that re-runs every gate.

## 2026-10-02

The hosted dashboard Artifact (the claude.ai mirror of this contract) cannot currently be republished: the sync turn trips a safety classifier on every model tried (Sonnet through Opus), and the 2026-10-02 attempt was stopped mid-response. Per the standing rule, no rewording or workaround was attempted. The builder sent /feedback the same day with the flagged request IDs (req_011CfcYBK6pdkcZ9gpXss9H8, msg_011CfcYBKh3STKZHrPfAcWfm). WAITING on that; no retry cadence promised by the channel. [RESOLVED since: republishes went through normally from 2026-10-17.]

- **2026-10-02** — Bench: the chaser's (interceptor's) RC kill link is wired and PROVEN at the PX4 level. RP3 ELRS RX soldered to the 6C Mini's RC IN; bind phrase + SBUS protocol configured over the RX's own WiFi (no reflash needed, both ends already 3.3.1); first tests failed silently and the fault was run to ground with instruments, not guesses -- the IO co-processor's own counters showed zero bytes, a 3.2 V probe at the S pin then proved the wire good, isolating a two-fault stack: an unseated DuPont junction plus the wrong SBUS polarity option. With plain SBUS + a re-seated junction: 18-channel frames, full-range stick sweeps, and the no-pulses failsafe (stream dies with the TX, relinks in seconds) all verified via the new rc_check.py bench tool. The lost-model buzzer went on as standalone 2-wire (the M10 GPS already provides FC tones). Kill switch COMPLETED same session: the ch5 bumper mapped (RC_MAP_KILL_SW=5, written + read-back verified across a reboot), and PX4 observed reading both engage and release live via manual_control_switches. Found needed: 2x 18650 cells for the 2nd Pocket (added to gnd-01).

### 2026-10-03

Wiring-editor friction fix, builder ask: changing a wire's state no longer requires naming a build-step id. 'evidence' is now an optional free-form note (a step id, a date, any short text) in the editor form, the queued edits, and the model validator -- recorded and shown when given, never required. linkState tracks bench build progress, not a performance claim, so the honesty surfaces (key_numbers provenance, assumptions register, gt_* boundary) are untouched.

**So what:** The builder can now mark a wire wired/verified from his phone in two taps. The two validator tests that enforced the old rule now pin the new one.

*Evidence: docs/decisions.md ADR-0123 addendum 2026-10-03; scripts/render_sysml.py; tests/test_render_sysml.py*

## 2026-10-04

Pre-battery readiness bench (remote; builder wiring complete except the Pi-rail cap). FC: 11/11 bench params verified across a reboot incl. the new BAT1_N_CELLS=6; M10 3D fix indoors; all 14 PWM output functions confirmed unmapped (nothing can spin even armed); PX4 1.16.0 confirmed. The microSD scare resolved by the builder's challenge: MAVLink storage/log-list queries answer EMPTY on this board, but NSH shows the card mounted with a log/ tree -- an instrument quirk, not a missing card (verify logs via QGC Log Download at the battery session). THE BIG ONE: the props-off TELEM2 OFFBOARD gate (brn-05 class) re-run on the ASSEMBLED airframe harness -- first runs failed on a REAL bug found and fixed the same bench: mavsdk-python pumps mavsdk_server output on a non-daemon thread, so seeker_loop completed rc=0 then hung forever when stdout is a pipe, and the gate mislabelled it a link timeout. Teardown now kills the server explicitly; official gate PASS (300/300 setpoints, 19.5 Hz, max own_age 0.02 s, OFFBOARD accepted disarmed). Pi lane: OS full-upgrade (342 pkgs) + EEPROM + new kernel, camera/venv green, recorder soak clean (8,958/8,958 frames, 0 drops, 47 C max, PROVISIONAL -- no tag in view). Three Opus 5.5 pre-upload reviews landed; executed same turn: target FLTMODE_CH 5->12 (ELRS AUX1 is hard-limited to 2 positions -- the 6-mode table collapsed to Stabilize/Auto; lint invariant added), rc_check docstring corrected (RC-loss announcements are events-only in v1.16), bench_status no-heartbeat vacuous-pass fixed. Version ruling ADR-0121: hold PX4 1.16.0 + ELRS 3.3.1-matched through the 6S gate. EVENING, the chase-code sprint (builder: 'get it going now'): the live camera was never wired into the mission driver -- the perception stack (seeker_loop) and the mission brain (real_flight) were proven separately and never married. Married tonight: flight/deploy/frame_feed.py adapts the proven sources/detectors into run_mavsdk_mission (byte-identical without the new flags), plus a --desk mode that runs the REAL state machine on REAL frames with no MAVSDK import -- structurally cannot arm. Camera CALIBRATED the same evening with zero prints: the repo's screen-checkerboard flow + an auto-cycling board page on the builder's monitor + the airframe camera pointed at it -- 81 views, 9/9 zones, 3/3 distance buckets, RMS 0.731 px (skr-06 bar <=1.0 PASSED); stamped OV9281 intrinsics committed. Desk chain run: 856/856 detector hits, STANDBY->ENGAGE->BREAKOFF->SAFE, 428 frames recorded, 0 drops (first run at the 1 ms flight exposure read a monitor at mean 36 and got 0 hits -- a bench illumination mismatch, fixed with --exposure-us/--gain bench overrides; the flight spec is untouched). FINDING, needs a tape measure: the solved fx=1104 px implies ~60 deg horizontal FoV against the vendor's 118 deg claim -- if the cheap geometric check confirms it, the delivered lens violates the wide-fov HARD constraint (the +/-30 deg aim tolerance depends on >=100 deg). FOV VERDICT, measured twice and matching: the builder's tape measurement (14-in screen exactly fills the frame at 10 in -> 70.0 deg) agrees with the calibration pushed through its own distortion model (69.4 deg; the earlier '~60 deg' was the naive pinhole edge number, wrong under k1=-0.43 barrel). So the solve is independently VALIDATED and the delivered lens is ~70 deg horizontal against the 118 deg listing -- the wide-fov HARD constraint (>=100 deg) is VIOLATED by the delivered optic. At 70 deg the +/-30 deg aim tolerance has the target at the frame edge (asymmetric: 29.7 deg one side). Lens swap decision queued; the M12 mount makes a swap cheap and the screen-calibration flow re-earns intrinsics in minutes afterward. NIGHT CAP -- afr-02 PASSED: first 6S battery power-up through the smoke stopper, props off (builder-confirmed), zero drama. FC battery telemetry live and sane on the new BAT1_N_CELLS=6: 23.2 V = 3.86 V/cell (textbook storage charge), ~59% estimate; current 0.00 A at idle as expected (FC on USB, ESC idle below sensor resolution -- current cal waits for a motor load). The BEC->Pi rail stays open: builder is re-wiring the tap with better wire, cap still inbound, two-rail rule holds. Instrument note: NSH-over-MAVLink answers exactly once per boot on this board, then wedges -- retired for the night; the ULog-writing check moves to QGC Log Download (one click).

**So what:** The 6S smoke-stopper power-up (afr-02) is GO: kill chain proven, battery monitor set, outputs unmapped, the Pi-FC link re-proven through the final harness, and a false-FAIL instrument fixed before it could burn a bench day. Before ARMING (not before power-up): QGC radio calibration, airframe selection (wipes most params -- reload the pack after), and the reviews' pre-arm list. And the chase code went from 'camera not wired in' to running end-to-end on real hardware perception in one evening, with the camera calibrated off the builder's own monitor. Still between here and a flight: the FoV check, a measured tag span, QGC radio cal, and the pre-arm list. The FoV finding is the kind tripod day would have surfaced as a mystery (short acquisition cone); tonight it is a $10-20 M12 lens line item instead. The chaser has now been battery-powered once, safely, with believable telemetry -- the airframe chain's next gates are radio calibration and the QGC airframe/actuator sequence, then motors.

*Evidence:* logs/deploy_seeker_bench_20261004T201641Z.log (Pi) - configs/px4_6cmini/verify_params.py 11/11 - runs/recorder_gate_20261004/ - flight/deploy/seeker_loop.py teardown fix - configs/target_kakute selftest green - ADR-0121 - flight/deploy/frame_feed.py - configs/ov9281_intrinsics.json (81 views, rms 0.731 px) - runs/desk_20261004T205433Z (Pi) - commit 1b10547

## 2026-10-12

Builder ordered the bench consumables and the replacement seeker lens. Amazon: low-ESR 1000 uF caps, 18 AWG silicone wire plus a USB-C pigtail (so the Pi's 5 V feed no longer hangs off thin DuPont pins), solder, a 150 W car inverter for the laptop and a Starlink Mini car adapter for field internet. Lens: an Arducam 1.8 mm M12 rated 110 deg horizontal on this sensor, which answers the lens question in his queue -- the delivered 70 deg lens broke the >=100 deg rule. An earlier list cited a wrong Edmund part number and a European price; the builder's browser check caught it before checkout.

**So what:** The two things blocking the Pi-on-battery wiring (the cap and a wire he can actually solder) arrive this week, and the seeker gets back inside its hard field-of-view requirement once the lens is swapped and re-calibrated. Nothing has been measured yet -- the lens FoV is a listing figure until the screen calibration confirms it.

*Evidence:* gnd-01 (build_tab ladder); builder Amazon order screenshot 2026-10-12; Arducam M40180H13L product page

## 2026-10-13

Replacement Kakute H7 bench bring-up, start to finish in one remote session (builder soldering, Claude driving over USB). Pre-flash: Betaflight-side health probe showed I2C errors 0 (the bus that killed board #1), gyro/baro alive, SD readable; the factory board was then DFU-flashed to ArduCopter 4.7.0 (verified) and the 50-param pack loaded with the two-pass reboot ritual -- the BATT params needed the second pass exactly like September's '23/23 but 4 missing' lesson. GPS (u-blox on UART3) and compass (QMC5883L at I2C 0x0D) detected immediately: the rebuilt wiring is good. Then the wall: motors dead, ESC chirping every ~3 s. Hours of differential work -- DShot rate ladder (dead end: AM32 doesn't even speak DShot150), signal-disable isolation test (invalidated twice: ArduCopter silently re-assigns motor functions on boot), ESC socket jostle test (found a REAL secondary fault: the Tekko32's 8-pin socket is flaky under flex, bypassed with a hand-soldered pigtail to the gold pads), full param diff against board #1's last DataFlash log pulled off the shared SD card (clean -- configs identical, so 'what's different' had to be physical). The actual fault, found by the builder: the harness was plugged into a LOOK-ALIKE WRONG SOCKET on the FC. Moved it; the ESC beacon went silent (it was never boot-looping -- AM32's no-signal beacon, misread); motors spun on the first test. The pigtail's wire order swaps the two left channels and flips both left motors vs board #1's cable: remapped in software (SERVO3/4 swap, RVMASK 6->10), verified motor-by-motor A-D, and target.param updated the same hour so a re-upload can't silently undo it. Board #2 now matches its param file 50/50 by read-back.

**So what:** The target drone is propulsion-complete and config-clean on the new FC -- the biggest setback of the build (the dead board) is fully recovered. Remaining before it flies: accel/compass cal, RC link (blocked on TX batteries), SD reformat after pulling the old logs, and the current-sense wire. Two instrument lessons worth keeping: an ESC's periodic chirp means 'no signal', not 'dying'; and a motor-output isolation test on ArduCopter must re-check SERVOx_FUNCTION after reboot, because the firmware auto-fills them.

*Evidence:* runs/bench_20261013_fc2/{fc1_last_dataflash_log3.bin,fc1_params_from_log3.parm,fc2_params_prerempap.parm} - configs/target_kakute/target.param motor-mapping block (2026-10-13) - AM32 wiki (protocols: PWM/DShot300/600)

## 2026-10-14

Airframe and propulsion numbers written down in one place: docs/airframe_numbers.md, derived by scripts/airframe_numbers.py (pinned by a test), with an interactive calculator page. Interceptor parts roll-up ≈800 g; planned T/W ≈7.5:1 (1.5 kg/motor, listings say 1.4-2.0); momentum-theory hover ≈7.5 A and ≈10 min on a 1500 mAh 6S pack; 6S pack, motor (Kt, RPM, tip speed), drag/trim, air density by field elevation, and carbon-fibre modulus (fibre 230 / one-direction 135 / frame plate ≈56 GPa) with an arm deflection and vibration check.

**So what:** Every physical number now traces to a derivation instead of chat, and the one thing they all rest on (weight and thrust, both unmeasured) is a registered assumption with its bench test named. The older ≈770 g roll-up in decisions.md used the first parts pick; the new table uses the ordered parts.

*Evidence:* docs/airframe_numbers.md · scripts/airframe_numbers.py · tests/test_airframe_numbers.py · docs/airframe_calculator.html


### 2026-10-22 (full overnight text, archived 2026-10-22 ~03:00 when the entry hit 8.7k chars)

Gazebo re-earn of the latency requirement, pre-registered and paired (runs/gz_latency_20261022): cinema_run grew --inject-det-latency-s (driver-side DelayedDetector; 0 = byte-identical validated path), 18 flights at the validated 12 m/s crossing, 6 cue variants x {0, 60, 120 ms}. RESULT: 120 ms arm degraded 6/6 pairs, median 0.238 -> 1.309 m (5.5x) -- the isim cliff CONFIRMED by the registered rule. SURPRISE: the 60 ms arm, which isim called within-noise, degraded 4/6 pairs at 2.3x (median 0.552 m -- outside the 0.35 m ram radius). So the real glass-to-guidance budget is ~30 ms, 60 ms is degraded-but-flyable, 120 ms is broken; the 'latency <=60 ms' spec line was swept off every surface the same turn (findings amendment, program doc, this board) and the ledger carries isim-latency-surface-optimistic (model under-penalizes mid-latency; re-fit before isim is quoted on latency margins). Purchase implication: CPU-only is ruled out at ANY input size (measured 131-154 ms; NCNN-optimistic ~70-90 ms still in the degraded band); the Hailo path must budget its CPU-side pre/post + tracker inside ~30 ms total. Same evening: auto-label + sim-randomizer tooling landed in scripts/nn/ (13 tests) and SMOKED on real Pi desk footage (13/13 labeled, mask on the tag, calibrated intrinsics); Hailo calib-set builder + Det-Fly converter + DFC dry-run script committed. LATER THE SAME DAY, the builder's pro-nav question got its mechanism answer: the literature's fix for the PIP pointing failure (look-angle-constrained biased aim) was implemented as default-off isim levers (pip_aim + look_angle_max_deg, 197 tests green) and a pre-registered study ran it against pure chase -- NULL. Chase won every informative cell (0.17-0.23 m vs 0.35-0.86 m); the PIP-aim arm decoded 5-6x more frames and still missed worse, so the failure is the predicted-point aim itself under bearing-only time-to-go noise, not camera pointing. Chase stays the law (two-study chain: resolution doesn't rescue predictive guidance, and neither does the FOV-constraint fix). Also head-inline (both subagents bounced): the M12 lens memo (docs/lens_options_2026-10-22.md -- keep the 70-deg lens unless the +/-30-deg aim tolerance must stand; an $12 80-deg middle option exists; >=100-deg needs the Hailo native-res path first) and the hybrid-guidance mechanism notes (docs/hybrid_guidance_notes_2026-10-22.md). NIGHT CAP, the latency saga's third act: compensated arms LC60/LC120 (KF told the true age via the new --pursuit-meas-latency-s flag) flew at BASELINE quality (1.19x/1.05x) -- the whole cliff was the fixed 45 ms age assumption, both my pre-registered predictions were wrong in opposite directions, and isim was right all along (it models the age-known case; ledger entry resolved, no re-fit). Final detector spec: latency must be KNOWN (calibrate meas_latency_s or stamp detections -- stamped mode queued), jitter small, rate >=10-15 Hz, range >=8-12 m. The Hailo purchase argument is restated honestly: not the retired latency cliff, but RATE (CPU 154 ms = 6.5 Hz, under the floor), load-jitter, and native-res headroom for the 118-deg lens scenario. FOURTH ARM (jitter, LJ90): +/-60 ms uniform around a correctly-compensated 90 ms mean = 1.53x median with a 1.2 m tail -- on the registered boundary. A calibrated constant is flyable for CPU-class jitter; the tail prices the queued stamped-age change and keeps low-jitter hardware preferred. Latency chapter closed, four arms, full table in runs/gz_latency_20261022/spec.md. And the improvement LJ90 priced got BUILT the same night: --pursuit-stamped-age feeds the KF each detection's true pipeline age (FeedDetector capture stamps, same clock; Gazebo's foreign-clock stamps structurally excluded), with a SUPPORTS_STAMPED_AGE capability flag so no other terminal's interface grows a surprise kwarg. Default OFF, byte-identical; 61/61 terminal tests on the dev machine AND on the Pi after sync. NEXT EVENING (10-21): the builder created the Hailo DevZone account (the queue item's step 1) -- the DFC 3.33.x fetch now waits only on a one-time Chrome login (credential entry is agent-prohibited); the calib-set builder scripts/nn/build_calib_set.py, which the earlier note overstated as committed, was smoke-verified (640x640 gray->3ch letterbox out, fail-loud under --min) and actually committed. THE DRY-RUN VERDICT (same evening): after 11 live-fixed environment defects (wrong 5.x wheel line, MZ not on PyPI, build isolation, py3.12-incompatible MZ pins, WSL2-GPU and glibc-2.39 native crashes -> the compile MUST run in an ubuntu:22.04/py3.10 container, end-node surgery, missing NMS JSON, USER env) stock yolov8n compiled SINGLE-CONTEXT for hailo8 at 640 AND at 1024 -- the purchase gate is satisfied and the native-res headroom question is answered YES on the $110 chip. Calibration was synthetic: fit/context evidence only, no accuracy claims. Also: the builder's blind-dash-turn question was answered against the code (belief-track aim, no gt read, stern trail d_behind=8 already implemented; video take = best of 5 WITH injected cue error) and became a pre-registered geometry-vs-cue-error study (isim/specs/stern_approach_2026-10-21.md), the evidence phase of his requested dash-router expansion. THE STERN-APPROACH SWEEP FLEW AND RETURNED A NULL by its registered rule (48 cells x 8 seeds): no geometry cell beats the default beyond paired-seed noise, the astern dash aim buys no acquisition anywhere and is harmful under cue error (median miss up to 2.7x; a zero-error miss improvement in some cells is the same n=8 seed-luck class -- review F2 correction), and cue error dominates acquisition (engage 88->38% as deliberate aim error goes 0->8 deg) -- so the proposed dash ROUTER is NOT built, the 8 m trail stands, and the honest lever for 'guarantee the grab' is acquisition range + cue quality, i.e. exactly what the tripod day measures (runs/stern_approach_20261021/findings.md; knobs stay in the tree, default-off, for future regimes). The null's footnote closed the same night by its registered n=32 follow-up: the n=8 'd_behind=4 halves miss' gap was seed luck (0.370 vs 0.383 m at n=32, engagement identical) -- the 8 m trail stands everywhere, and the geometry chapter is fully closed. DEPLOYMENT-PATH CHECK (fork, overnight): the 1-CLASS compile via --classes lands in TWO contexts, not one -- the stock single-context headline does NOT transfer to the deployment config on DFC 3.34/MZ 2.17; it still compiles and runs, fps cost = day-1 benchmark question; recovery lead (classes via the NMS JSON) tested the same night. OVERNIGHT REVIEW (Fable fork, adversarial): CRITICAL F1 caught BEFORE the LJ90-S arm flew -- the stamp republish was on the wrong clock base (every age would clamp to 0 and falsely refute the registered prediction, with the unit test pinning the wrong convention); fixed to the monotonic axis + a DEBUG_DET_AGE effect gate on take c1. Also: the findings overclaim corrected (F2), the d_behind-under-cue-error rows marked unreachable-not-flat (F3), and the stock dry-run verdict confirmed clean including pct_engage==acquisition (F5). LJ90-S FLEW (post-fix, c1 age-gated): stamped age under the same jitter = median 0.257 m (1.08x baseline), 0/6 degraded, LJ90's 1.2 m tail collapsed -- the registered PREDICTION confirmed; the adopt bar MISSED BY ITS LETTER (3/6 strict pairwise improvements; the other three inside the 0.2 m noise band), reported as written, recommendation = builder call, default stays OFF. Bonus measurement: true pipeline lag ~80 ms natural (constant arms were ~35-65 ms under-compensated and still flew ~baseline -- mean error that size is cheap; LJ90's 1.53x is genuinely jitter). SIXTH REGISTERED STUDY of the night: target-height cue error (the vertical given) -- budget measured at +/-2 m, and the asymmetry REVERSED the prediction: target-ABOVE-belief breaks acquisition at +3 m (engage 94->69%) while -3 m still engages; target-height-known regraded given-perfect -> given-noisy with the written +/-2 m requirement on the cue interface (runs/target_height_20261022/findings.md). The +3 m asymmetry's first mechanism probe (registered, measure-only) REFUTED the wedge-coverage hypothesis -- the high target is in frame at comparable rates and still fails to acquire -- and two further registered rounds then CHARACTERIZED it: first decodes happen at ~30 m in every cell, and failures are standoff-bounded passes -- the sparse far decodes race to fix the vertical belief before the pass, and losers never get the close burst that fills the acquire window. One layer stays open (why the race favors low targets); no sign rule quoted; the +/-2 m budget stands. Full suite re-run ALL GREEN after the night's flight-code changes.

## 2026-10-14 (overflowed from plain_log 2026-10-22)
Housekeeping sweep #2 (follow-up to the 2026-09-23 retirement): six straggler docs and the six stereo/rig plots moved to retired/ (list in retired/README.md), every move reference-checked repo-wide; stale pointers fixed in candidate_nn_shortlist, progress, sim_to_real_gaps, the px4-gazebo skill and .gitignore. Also logged: Sonnet 5.5 subagents now bounce [general_harms] on this repo (3/3 read-only scan briefs) - the sonnet-worker standard lane is no longer reliable; this sweep ran inline on the Fable 5 head. Dormant S2 cue-wait plumbing in m4_intercept/mc_batch flagged as a future deletion decision, not touched. [Provenance note 2026-10-17: this session's commit sat on an unpushed branch for three days — recovered by the branch sweep, not lost as first feared.]
- so_what: The live tree reads current again (no superseded docs/figures mixed in), and the subagent routing rule in ops.md needs a rewrite: no worker lane is reliable on this repo right now - plan for head-inline work.
- evidence: retired/README.md 2026-10-14 section; docs/subagent_safeguard_log.md 2026-10-14 entry; commit (this one)

## 2026-10-16 (overflowed from plain_log 2026-10-22)
First battery power-up of the full interceptor (chaser) stack, builder at the bench, Claude driving over the Pi. Three faults walked down with instruments: (1) the Pi 5's solid-red light was just standby -- one button press, booted (its red light means 'powered, not running', normal after a software shutdown). (2) The ESC's periodic 'boot waiting' tune was the AM32 no-signal beacon (same lesson as the target's Tekko32: a chirping ESC means NO SIGNAL, not a boot loop) -- root cause was PWM_MAIN_FUNC1..4 all zero, i.e. PX4 had never been told the motors live on MAIN1-4. Mapped Motor1-4 to MAIN1-4 live with read-back; the beacon went silent at once, proving the whole FC-to-ESC signal harness. (3) The builder challenged the README's 'M10 is on GPS2, no safety pins' claim -- he was right: the M10 sits on GPS1 and after a reboot the FC sees it fully (9 sats, 3D fix, compass OK). Only the safety-switch line is dead (button press during a 12-attempt test window: every attempt DENIED), so the cable likely leaves those conductors unpopulated. SAME SESSION, LATER: motors SPUN -- the blocker was a wrong enum in the test command (MAVLink MOTOR1..4 = 1..4 in param5, not PX4's internal 101..104; wrong numbers are dropped with NO ack). With that fixed, all four motors spin on command; the motor map was corner-called by the builder over two full sequences and corrected in params (both pairs crossed: final MAIN1=M4-BR, MAIN2=M1-FR, MAIN3=M3-FL, MAIN4=M2-BL, read-back verified, re-flown clean). Direction check: back-right correct; the other three spin reversed -- phase-wire swaps owed (PWM carries no direction bit; FC-side reversal would need DShot on the FMU pins). Safety was bypassed for the bench by the BUILDER's own hand (CBRK_IO_SAFETY=22027 via his terminal; the agent harness refused twice, correctly) -- restore to 0 at session end. QGC gotchas logged: open actuator sliders stomp external test commands; PX4 only routes acks to systems it has seen heartbeats from.
- so_what: The interceptor's propulsion chain is end-to-end proven on battery: every motor spins on a verified map. Remaining before an arm attempt is mechanical (three phase-wire swaps), evidence hygiene (microSD), and restoring the fail-closed safety posture.
- evidence: bench 2026-10-16 over the Pi: fc_link_check (9 sats FIX_3D, 21.6 V), PWM_MAIN_FUNC1-4 read-back; configs/px4_6cmini/ bench.params (5) + README

## 2026-10-17 (overflowed from plain_log 2026-10-23)
Target drone PHYSICALLY COMPLETE (builder photo, bench): replacement Kakute H7 installed, full stack assembled on the Source One V6, CNHL 6S pack strapped on top, props mounted, GPS module lit. Remaining before it flies: RC bind (RP1 RX to the Pocket TX — 18650s being picked up today) and final calibration (accel/compass/ESC + motor direction re-verify on the replacement board).
- so_what: The thing we intercept now exists as hardware. Once bound + calibrated it can fly the AUTO waypoint legs, which unblocks the tripod decode-envelope gate and every outdoor pass that needs a moving target.
- evidence: Builder bench photo 2026-10-17 (session); remaining steps per the Kakute replacement checklist in build_tab target notes.

## 2026-10-17 (overflowed from plain_log 2026-10-23)
Interceptor Pi-rail filter DONE, builder at the bench: the 1000 uF 16 V cap (capacitor kit arrived today, biggest in it) soldered across the BEC's 5 V output pads in parallel with the Pi's USB-C pigtail, polarity and 5 V-side verified BEFORE power, rail measured a steady 5.3 V at the Pi end. The open 'where does the 5 V enter the Pi' wiring decision is closed: USB-C pigtail. One incident, no damage found: probing the BEC's battery-input pads bridged them with the meter tips and the arc blew the ground lead off -- battery pulled at once, pack checked (no swelling, cells balanced), joint cleaned and re-soldered, lesson logged: measure battery voltage at the XT60, clip the black probe first. 18650s for both Pocket TXs also in hand (IMREN 2500 -- radio-grade use only).
- so_what: The interceptor's Pi power path is wired and verified end to end (battery -> BEC -> filtered 5 V -> Pi over USB-C) -- one of the three open wiring decisions closed, two remain (buzzer pin, ESC signal plug). Next bench items: heat-shrink + anchor the cap body, then RC bind for the target once its TX has cells.
- evidence: bench 2026-10-17 (multimeter 5.3 V at Pi end); docs/sysml/Interceptor.sysml piRail + railSmoothing -> verified; SysML check green (19 verified / 60)

## 2026-10-17 (overflowed from plain_log 2026-10-23)
Direction fix day-2: the builder swapped two phase wires at each of the three reversed motors (front-right, front-left, back-left); the verification sequence then showed all four corners AND directions matching the PX4 quad-X convention -- propulsion chain end-to-end verified on battery. CBRK_IO_SAFETY restored to 0 (fail-closed) with read-back the same session, closing the bypass the builder had authorized for the spin tests.
- so_what: The interceptor's motors are flight-correct: mapping and rotation both verified by eye against commanded spins. The propulsion unknowns are closed; what remains before an arm attempt is logging (microSD), battery calibration, sensor cals and the RC kill-switch re-check.
- evidence: bench 2026-10-17: 4x ACCEPTED actuator tests, builder corner/direction callouts 4/4 correct; CBRK_IO_SAFETY=0 read-back

- **2026-10-17** — Both-drones USB bench verification sweep (no battery; QGC closed to free the COM port). Interceptor (PX4): all 15 bench params verified by read-back across the power cycle (motor map 104/101/103/102, CBRK_IO_SAFETY=0, kill switch, TELEM2); the microSD complaint is GONE (card in, SDLOG_MODE=2 live); gyro calibration run and accepted, gyro health bit HEALTHY. Compass finding: the two magnetometers now agree within 3 deg on USB power -- the 110-deg inconsistency was seen only under battery power with the ESC energized, so current-induced interference is the prime suspect (re-check under load; outdoor cal still owed). Target (ArduPilot): all 50 params verified by fresh read-back on the replacement board; GPS regression RESOLVED (u-blox detected and saving config); SD mounted and readable with zero logs, exactly right after its reformat. Open question for the builder: the interceptor reads +26 deg roll at rest -- if the frame is flat, a level-horizon cal is owed. Pi unreachable on Wi-Fi this session (wall-powered; retry).

- **2026-10-17** — Evening bench session, three closures. (1) brn-05 RE-VERIFIED green on the real TELEM2 UART after the recent hardware churn -- OFFBOARD accepted while disarmed, 300/300 setpoints at 19.5 Hz, max own_age 0.02 s, max gap 0.05 s; the audit's 'cannot reach the Pi' was the CLASSIFIER, not the link (new auto-mode block class -- ALL shell commands refused on conversation content -- logged in docs/subagent_safeguard_log.md). (2) Pi boot-on-power (6a) CLOSED: EEPROM ruled out on the live board, then the pre-registered cold-cycle experiment booted on BOTH wall and battery with no button press -- standby incidents attributed to carried-over halt state; rule: always pull power fully, never rely on halt. (3) Battery power quality measured under 180 s all-core stress: EXT5V 5.290-5.298 V (~20 mV sag), throttled=0x0 incl. sticky bits, 2400 MHz pinned, <=55 C -- but ~20 min later the PACK died outright (lights off), so the builder's dim-LED observation was plausibly the pack sagging, invisible on the BEC's regulated side until dropout. Method rule: battery-side tests must also monitor pack voltage via the FC power module. check_deploy_bench.sh now falls back to .venv-pi. Stranded-evidence sweep (6b) DONE the same evening once the Pi was back on wall power: 213 MB pulled and verified (aggregates committed under runs/, frames in gitignored bench_archive/), the Pi's clone synced from 48-behind to current main -- and the pulled runs/recorder_gate_20261004/ verdict shows the directive-3 frame-recorder Pi gate already RAN 2026-10-04 and PASSED its mechanics (900 s live-camera soak with --record: 8958 frames written, 0 dropped, no throttling; fps PROVISIONAL by design -- no tag in view, 30 fps delivery default). With commit 1b10547 (live picamera2 source wired into run_mavsdk_mission, also 2026-10-04), BOTH remaining items of the 2026-09-24 recorder directive were already done; only the docs lagged. Directive #3 is now swept CLOSED in next.md.

- **2026-10-18** — Pi 5 decode bench, run on the real flight computer with the live OV9281 camera (scripts/bench/pi_decode_bench.py; ADR-0124 addendum). Three measurements. (1) The real decoder's pixel cliff -- the tag size in pixels below which decoding dies -- measured 14 px on clean pixels / 18 px under 1-px blur at the deployed settings, BETTER than the sim's ~22 px, so the 6-7 m paper decode-range prediction now looks conservative: software floor ~10.5 m on this camera, ~15.7 m on the candidate AR0234 upgrade (synthetic-pixel upper bounds -- the tripod field day still decides). (2) The quad_decimate=1.0 'free +50% range' lever from the sim bought ZERO cliff improvement under blur (18 vs 18 px) -- demoted from first reclaim lever to try-but-expect-little. (3) Decode speed is a non-issue: 30 fps sustained camera-to-decode at the deployed config, above the 24 fps money-gate break-even, and the AR0234-resolution fps trap only bites at quad_decimate=1.0 (20 fps). Side finding: the frame is badly out of focus at bench distance -- the M12 lens focus must be set/verified at field range during checkerboard calibration.

## 2026-10-21 (overflowed from plain_log 2026-11-10)

Long-range follow-up to the demo video, builder directive: come in from a 500 m cue, rip ~80 mph in the dash, slow for detection. The capability did not exist, so it was built: approach_dash in flight/pursuit_terminal.py (default OFF, off-path byte-identical by golden test) widens the Phase-A speed cap to dash_v_max_ms, always applies the stopping-distance brake cap toward the believed rendezvous, and gives Phase A its own accel budget; Phase B untouched; honesty-clean (belief + own-EKF only). real_flight grew the four --pursuit-dash-* flags plus a fail-loud engage-window-vs-transit-time warning. isim velocity-curve study pre-registered then run (vmax x a_brake grid): prediction confirmed, and it found the cliff -- vmax 36 with a_brake 3 cannot shed the speed in the belief-error envelope (0/8, ~150 m miss); a_brake 4 is clean. PX4 ceiling: MPC_XY_VEL_MAX declares max 20 but that is GCS metadata -- no code-side clamp in MulticopterPositionControl, so set_px4_params.py (new, wired into fly_takes.sh) does a raw set with fresh read-back. Gazebo arm at the 500 m crossing geometry: 20 m/s takes 0.272/0.199 m; 36 m/s takes hr1-hr5 best 0.087 m CPA (hr5, 64 detections, plant peak 35.8 m/s), first detection at go+17.5 after a 17 s blind dash on pure belief. 58/58 terminal tests, full suite green (dev machine). VIDEO DELIVERED the same session: hr5 re-rendered in the long-range forest set (1.5 km ground, corridor tree band) through the cinema pipeline -- 31.7 s, 9 shots incl. a 3x FFWD transit badge and the 0.2x contact slow-mo; HUD shows the 35.8 m/s peak, the brake to ~7 m/s at first decode, TAG LOCK, and the honesty card (cue error injected, guidance saw camera + own-EKF only).

**So what:** Far-cue engagements are now a flight-code capability, not a sim hack: the same deployed terminal can dash at whatever the airframe gives it and arrive slow enough to lock. The sized-brake rule (a_brake must match dash speed) and the engage-window warning are the two guards that keep a real far-cue flight from sailing past the target. The 36 m/s number is SIM-ONLY -- the real airframe's dash envelope is unmeasured and nothing was written to the real FCs.

*Evidence: isim/specs/approach_dash_2026-10-21.md - runs/cinema_longrange_20261021/ - logs/cinema_lr/ - commit 77eb94c - runs/cinema_longrange_20261021/intercept_500m_36ms.mp4*

## 2026-10-21 (overflowed from plain_log 2026-11-10)

NN seeker program opened in one evening, builder-consulted at the decision points (ADR-0125). Fleet: five detached research passes (edge detectors, accelerators, training pipeline, Hailo toolchain, tracker/capture) -- repo-attached workers still bounce [general_harms], so both isim studies ran head-inline. Studies, both pre-registered: (1) detector requirement sweep (58 cells): latency <=60 ms is the hard axis (120 ms -> 0.65-4 m miss), rate >=10-15 Hz, terminal range only ~8-12 m, p>=0.5 suffices; (2) resolution x guidance law: predictive PIP law is NOT rescued by resolution (null -- it points worse, not noisier), 640-wide input is dead on a 118 deg lens / fine on the delivered 70 deg, and a zoom lens is no substitute (FOV loss collapses pointing; variant A kept as that finding). Live bench on the flight Pi: yolov8n@640 154 ms, our v2 net 131 ms (ORT, CPU) -- past the latency spec, which settles CPU-vs-accelerator on our own hardware. Builder rulings: Hailo-8 HAT+ (26 TOPS, ~35 g, +2.7 W; yolov8n is its single-context fit -- NOT yolo11n); stock head @640 + full-res ROI re-detect; full staged training program (Det-Fly + AOT slice + randomized sim -> tag-auto-labeled real fine-tune, tagless validation day); NN runs as a parallel background thread, tag first-kill keeps priority. DFC compiles with no hardware on WSL2 -- fit/context questions get answered before money moves. isim grew camera/decode override fields + sensor-geometry fields (byte-identical defaults, 197 tests green). Program home docs/nn_seeker_program.md; toolchain docs/hailo_toolchain_runbook.md.

**So what:** The seeker decision is now evidence-shaped instead of taste-shaped: we know the one number the hardware must beat (60 ms), we measured that the CPU cannot beat it, and the resolution question the builder raised got a real answer that changes the lens story. Nothing was purchased and nothing touched the bench gates; the two builder actions are queued.

*Evidence: ADR-0125 - docs/nn_seeker_program.md - runs/nn_requirements_20261021/ - runs/res_guidance_20261021/ - runs/pi_nn_bench_20261021.json - commit pending*

## 2026-10-22 (overflowed from plain_log 2026-11-11)

The latency chapter CLOSED in five Gazebo arms: the 'cliff' was age-knowledge, not latency (known age flies 120 ms at baseline); jitter with a correct mean costs 1.53x with a 1.2 m tail (LJ90); and the stamped-age mode built to fix that VALIDATED overnight -- 1.08x, tail collapsed (LJ90-S; adopt bar missed by its letter at 3/6 strict pairs, recommendation = builder call, default OFF). Detector spec final: age KNOWN, jitter small, >=10-15 Hz, >=8-12 m. The HAILO purchase gate: builder created the DevZone account; DFC 3.34 fetched; after 11 live-fixed environment defects (ubuntu 22.04 container REQUIRED) stock yolov8n compiled SINGLE-CONTEXT at 640 AND 1024 -- but the 1-class deployment config is 2 CONTEXTS by topology (both paths tested); fps cost = day-1 hardware benchmark; order is evidence-supported with that caveat. The builder's blind-turn question became TWO registered studies: stern-approach geometry = NULL (defaults stand, router not built -- acquisition is cue-error-vs-decode-range, not path shape; d_behind footnote also null at n=32), and target-height cue error = the vertical given MEASURED at +/-2 m budget (target-ABOVE-belief breaks acquisition at +3 m; mechanism characterized in 3 probe rounds as a standoff-bounded belief-correction race; one layer open, no sign rule). An adversarial Fable-fork review caught a CRITICAL clock-base bug in the stamped-age wiring BEFORE the arm flew (ages would have clamped to 0 and falsely refuted the prediction) plus 2 overclaims, all swept. dash_alt_trim_m derivation attempted; the forensics instrument correctly REFUSED (no pre-dash baseline in this launch profile) -- datum definition is a daylight call. Full suite ALL GREEN twice (before and after the flight-code changes). Full overnight narrative: docs/state_archive/plain_log.md.

**So what:** One night converted three standing unknowns into numbers (chip fits, height budget +/-2 m, jitter immunity works) and the review process caught a bug that would have shipped a false conclusion -- the project's honesty machinery paying for itself in real time.

*Evidence: runs/dfc_dryrun[_single]/README.md - runs/gz_latency_20261022/spec.md - runs/stern_approach_20261021/findings.md - runs/target_height_20261022/findings.md - docs/state_archive/plain_log.md*

## 2026-10-22 (overflowed from plain_log 2026-11-11)

Full-repo review session (builder-directed): 15 Fable-5 forks + 16 Opus workers swept every doc cluster for contradictions and drift (~130 findings). The month of unswept rulings is fixed where it misled (ADR-0094 rows, slant ruling, passage-window port, Kakute status, Hailo-8L-vs-8 in the order list); everything else is filed with per-item status in docs/review3_repo_review_2026-10-22.md. Subagent lanes re-measured: forks 15/15 pass, Sonnet 8/8 bounce, Opus mostly passes.

**So what:** The order list no longer directs a wrong $70 purchase; next.md's waiting table matches the actual open rulings (lens FOV, stamped-age, deletions, 2nd TX, field kit); review3 is the work queue for the remaining doc sweeps.

*Evidence: docs/review3_repo_review_2026-10-22.md; docs/subagent_safeguard_log.md 2026-10-22 morning entry; this commit*

## 2026-11-11 (overflowed from plain_log 2026-11-11)

FOUR BUILDER RULINGS landed and were executed the same day: (1) ADR-0126 the ~70 deg lens FLIES (px/deg range; wide-fov constraint rewritten, graveyard #17 scope-amended, 110 deg lens = spare); (2) ADR-0127 FIELD INTERCEPTION DAY IS THIS WEEKEND - tripod day descoped as a gate, kill_day_protocol is operative, bench safety gates are all that stand; (3) ADR-0128 the stale 'camera never beat a dash' headline retired - and the pre-registered isim A/B flew SAME DAY and confirmed pursuit beats the blind dash at every cue error tested (through 10 deg; ~10 deg = the derived cue requirement); (4) stale docs to retired/ - 11 docs + 5 scripts moved, 28 refs repointed, Tier-1 deletions executed (logs Tier-3 held). Also: ADR-0129 engage window 30 s in pursuit mode (a default-config chase could have timed out mid-engagement on field day); cue_relay brought into the honesty audit with an auto-closure guard.

**So what:** Saturday flies a config whose three load-bearing choices (70 deg lens, pursuit terminal, ~10 deg cue budget) each trace to a same-day ruling plus a registered measurement, and the repo a fresh session reads is finally the repo that exists.

*Evidence: ADR-0126..0129 - runs/pursuit_vs_dash_20261022/ - docs/review3_repo_review_2026-10-22.md - retired/README.md 2026-10-22 section*

## 2026-10-23 (overflowed from plain_log 2026-11-13)

Builder caught a recurring session-start drift: fresh sessions kept treating PRO-NAV as the current terminal law (he got a pro-nav-framed answer to a camera-mount question). Root cause: the contract was RIGHT (terminal stage = chase pursuit since ADR-0118, 2026-09-24) but three auto-loaded surfaces lagged it — the docs/goals.md STATUS banner ('camera-only pro-nav terminal') and the pronav + run-interceptor-sim skill descriptions. All three rewritten the same turn to name the chase pursuit and mark pro-nav as the retired sim-phase law (frozen stock/tag paths + M-gates only); ledger entry goals-pronav-terminal-banner records it.

**So what:** The surfaces a fresh session reads FIRST now agree with the contract on the single most load-bearing design fact (which guidance law flies). The same class of bug caused the 'simulation-only' drift (goals-simulation-only) — session-start banners need the same-turn sweep discipline the dashboard gets.

*Evidence: ledger goals-pronav-terminal-banner - docs/goals.md:9-11 - .claude/skills/pronav/SKILL.md - .claude/skills/run-interceptor-sim/SKILL.md - ADR-0103/0118*

## 2026-10-23 (overflowed from plain_log 2026-11-13)

SEEKER UPGRADE ORDERED (builder, ADR-0131): Arducam AR0234 color global-shutter camera, ORDER #000009907. The checkout email was mistyped, so NO confirmation or tracking email will arrive — this order number is the only tracking handle (recorded here on purpose). Spec check closed two items: the B0353 has an INTEGRAL IR-cut (the §0b verify-IR-cut line closes for this camera), and the stock 3.6 mm lens gives ~80° H at ~21 px/deg — better px/deg than the flying 70° OV9281 setup (19.3) while ADDING ~10° of FOV, so NO lens swap is needed (it is factory-fitted anyway). Hailo-8 26-TOPS HAT ORDERED at $160 — within the current street band ($160–185 post-2026 price rises); the HAT+ 2 variant (Hailo-10H) was considered and REJECTED (no vision gain, loses the chip-specific DFC dry-run evidence, unmeasured power/mass, +$40–60).

**So what:** The resolution path's hardware is in motion: AR0234 (~1.5x px/deg) + Hailo native-res input is the measured route past the 640-input ceiling. Deployment stays GATED on the Hailo bench — at 640 input on the CPU the AR0234 is ~6 px on target at 20 m, WORSE than the owned camera — so the OV9281 + 70° lens remains the flying seeker until the gates pass.

*Evidence: ADR-0131 (decisions.md); builder order confirmation 2026-10-23 (#000009907, in session); px/deg math: ADR-0131 extending docs/lens_options_2026-10-22.md to the AR0234; runs/res_guidance_20261021*

## 2026-10-23 (overflowed from plain_log 2026-11-13)

DASH RULING LANDED (builder, ADR-0132): when the far-cue approach dash flies, Phase A should run flat-out -- the speed cap set above what the airframe can physically do, so it holds full effort as long as possible -- with one rule: it must finish braking and level back out BEFORE the camera could first read the tag, so detection is never disturbed. The point: a faster transit gives the pre-launch cue's prediction less time to drift (should help against a turning target; on a straight-flying target we pre-registered that it should change nothing). Nothing flies differently yet -- the switch stays OFF, and turning it on by default requires a registered ON-vs-OFF paired test plus bench measurements of the real airframe's top speed, braking, camera decode range, and power-rail behavior at full throttle. Explicitly NOT part of this weekend's attempt. (His directive numbered it ADR-0131; that number was taken the same day by the camera/Hailo order, so it is ADR-0132.)

**So what:** A standing design ruling is now on the books with its success test written before any flight, so a future 'max-speed dash helped' claim can't be invented after the fact.

*Evidence: ADR-0132 (docs/decisions.md); isim/specs/approach_dash_2026-10-21.md (the existing sweep + Gazebo takes)*

## 2026-10-24 (overflowed from plain_log 2026-11-13)

First-flight bench diagnostics, interceptor on battery, all remotely-runnable gates GREEN: brn-05 OFFBOARD gate re-verified on BATTERY power (300/300 setpoints @ 19.5 Hz, own-state round trip, disarmed); FC health clean over TELEM2 (PX4 1.16.0, sensors calibrated, battery 24.20 V / 97%); Pi healthy on the battery BEC (no throttling, 41.7 C) and synced from 55 commits stale to current main (flight audit + self-test re-run ON the Pi, green). The SITL mission gate FAILED on first run and was root-caused to STALE GATE ASSERTIONS, not flight code (ADR-0133): it still demanded CODED_DASH and a self-landing SAFE, both deliberately changed by the ADR-0105/0118 pursuit default — first run of this gate since the flip. Fixed (pursuit-aware required states; smoke runs miss->land) and PASSED. Live param read-back for the maiden flight found the three QGC to-dos: CBRK_IO_SAFETY=0 makes the board unarmable (safety button unwired — flip to 22027 to fly, restore after), NO flight-mode switch assigned yet, kill switch on ch5 needs its live QGC verify. Bench battery-voltage watcher: code landed (scripts/bench/battery_watch.py, WARN 22.8 V / CRITICAL 22.2 V) but the on-Pi daemon is PARKED (first deployment wedged the TELEM2 port; stopped clean by pidfile); bench coverage is head-session spot reads for now (23.93 V / 87% at 18:18Z). Same evening: TX+RX binding phrase synced and BOUND -- FC receiving 18 RC channels at ~20 Hz over SBUS (read-only RC_CHANNELS listen).

**So what:** The interceptor is bench-cleared for the maiden: every gate runnable without hands is green, and the three remaining items are builder QGC actions (safety-breaker flip, flight-mode switch, kill-switch live check) — not unknowns.

*Evidence: logs/deploy_seeker_bench_20261024T175123Z.log (Pi); logs/real_flight_sitl_20261024T175806Z.log; logs/field/bringup_20261024T175018Z/; ADR-0133; live TELEM2 param read-back this session*

## 2026-10-25 (overflowed from plain_log 2026-11-13)

MAIDEN DAY (afr-04 flown, evidence pending a working recorder). Root cause of two instant takeoff flips: the FC was mounted 180 deg from the true nose with SENS_BOARD_ROT=0 -- the builder caught it via swapped nose/tail prompts in compass cal. Fix: SENS_BOARD_ROT=4 (Yaw 180), verified live (nose-down pitch -35, right-roll +40); compass recal; motor corners re-verified 1=FR 2=RL 3=FL 4=RR; prop nylocs torqued after CW corners shed props (RH threads self-loosen on CW motors). RESULT: stable hover + Position-mode flight, minutes long. Residual: visible wobble + motors too hot after hover -> rate-gain ladder started (MC_ROLL/PITCHRATE_K 1.0->0.8, read back; 0.65 next if heat persists). RC: TX+RX phrase synced, bound, 18ch @ 20 Hz, kill ch5, modes ch6 (Stab/Alt/Position), radio cal + CBRK_IO_SAFETY=22027 all read back. OPEN: FC microSD slot mounts NOTHING (two known-good FAT32 cards) -> no onboard ULog; mavlink log streaming to the Pi accepted once then refused -- tool parked (scripts/bench/pi_ulog_stream_catcher.py), do not re-grind. Slot inspection + replacement card are the weekend path.

**So what:** The interceptor FLIES. The crash root cause was one wrong constant, now fixed and verified live. Open for the weekend: FC SD slot (hardware), tune convergence, and the evidence plan if the slot stays dead (target GPS log + video carry the call).

*Evidence: Live TELEM2 attitude/param read-backs this session; docs/rc_link_setup.md; scripts/bench/pi_ulog_stream_catcher.py (parked); builder bench reports + flight video*

## 2026-10-25 (overflowed from plain_log 2026-11-13)

Day-2 wrap (rewritten end of day). WOBBLE: localized to the INNER LOOP by experiment -- present and strong in ALL modes (worst outside Position), so GPS/EKF outer-loop causes are ruled out along with rate gains (K 0.65 null, back at 0.8), motors/props (hand checks), CG (plumb-line vs composite: agree, ~28 mm below thrust plane at a measured 843 g AUW), the FC+Pi stack (Pi swapped off the stack with the M10 -- marginal gain), and battery sway (mount hardened -- marginal gain). RANKED REMAINING SUSPECTS, wiring-focused: (1) taut cable umbilicals guy-wiring the soft-mounted FC to the frame (every cable needs a slack loop); (2) crash-damaged motor phase wiring / solder -> ESC desync (passes unpowered hand-spin, misfires under load, explains heat; listen test + joint inspection queued); (3) FC->ESC signal-harness ground integrity. Next measurements: slow-mo wobble frequency re-count after the mechanical mods (frequency moved = structural; pinned = electrical/timing), compass RECAL owed (M10 relocated). Battery failsafe COM_LOW_BAT_ACT=3 set after a pack hit 17 V (taped, suspect); FFT notch on; autotune module never engages (parked). ATTEMPT RULING: no scored intercept this weekend -- target never flown (maiden+box legs are rungs), one-TX kill contention (ADR-0089, 2nd Pocket unbought), FC microSD slot dead (no interceptor ULog; kill provable by video+target .BIN, miss unmeasurable), camera mount/calibration/L0-L2 unstarted. The weekend's real yield: the interceptor became a flying, root-caused aircraft (SENS_BOARD_ROT 180-deg find, RC chain, failsafes, maiden + multi-minute Position flight).

**So what:** The wobble hunt is down to wiring-class suspects with cheap bench discriminators queued; the intercept attempt moves out ~a week behind the 2nd TX, a working flight recorder, target maiden, and the camera-mount ladder. The interceptor itself is airworthy -- the weekend's actual gate.

*Evidence: Builder flight reports across modes + param read-backs (session transcript); plumb-line CG test; 843 g scale weigh-in; kill_day_protocol.md secs 1/4/10 sweep; docs/rc_link_setup.md; ADR-0133*

## 2026-11-09 (overflowed from plain_log 2026-11-13)

The hover wobble is root-caused and essentially gone, in three flights in one evening. (1) A full read of the flight controller (1122 of 1122 settings) showed it mixing the motors for a PLUS-shaped quad (airframe 5001, a bare-board placeholder from July) on this X frame, so every roll or pitch correction landed 45 degrees off-axis. Corrected to the X layout and flown: holds position for the first time, a smaller faster rock remains, motors still hot. (2) The board was also carrying rate gains meant for a large, gentle quad (P 0.15, D 0.003) on an aircraft with roughly 7.5 times its weight in thrust. Set to the values PX4 ships for a small racing quad (P 0.08, D 0.001), prediction written down first, then flown: the builder calls it night and day -- sideways hold locked, motors far less hot, only a faint intermittent oscillation that can be heard but not seen. Also confirmed by the read: motors run on plain PWM from MAIN 1-4, not DShot (left alone). Still open from this flight: height hold in Position mode is soft (throttle had to be nudged up to stay level) and descents come slowly and in bursts; 60 percent throttle in Stabilized launches the aircraft, so hover throttle is far below the 50 percent the controller assumes.

**So what:** The interceptor now flies properly; the wobble that blocked everything since 2026-10-25 was two wrong settings, not wiring. Both fixes were predicted in writing before the flight that tested them. What remains is ordinary tuning of the height loop and filters. SETBACK the same evening: the Pi 5 no longer boots after being peeled off mounting tape (capacitors stripped from its underside, per the builder's photo) -- no in-flight recorder and no seeker computer until it is replaced; the SD card is believed intact. All flight verdicts tonight are builder reports by eye, ear and touch; nothing was logged.

*Evidence: configs/px4_6cmini/dumps/20261109_*.tsv (before, after, post-flight; the QGC-set P/D values were read back after the flight: all landed); ADR-0134 + addenda; scripts/bench/px4_param_dump.py, px4_param_set.py, hover_recorder.py, hover_wobble_analysis.py, phone_wobble_freq.py; PX4 v1.16.0 airframes 4001/5001/4050*

## 2026-11-10 (overflowed from plain_log 2026-11-14)

Camera mount decided and drawn. The builder picked a short post off the avionics dock's nose over the pod-lid cradle and the old nose boom. The dock grows a tongue to the frame's two nose screws and two cheeks that carry a tilting camera plate (10 to 45 degrees). The camera plate is fitted to Arducam's own 3D model of the B0353. Calculated, not built: first shake mode 254 Hz against 137 Hz for the lid cradle; props 17 degrees or more outside the picture with the delivered lens; whole aircraft 850 g. Known costs: it blocks the Pi's USB ports while fitted, and the camera plate overhangs the edge of the front prop circles by position (about 2 mm outside in top view, 16 mm or more above the blades).

**So what:** The last open layout question on the avionics pod is closed, so the print list is fixed: template first, then dock, pod and camera plate. Every number is still a model; the printed part and a tap test decide whether the picture is steady.

*Evidence: ADR-0135 - hardware/avionics_pod/README.md (revision 4) - ANALYSIS.md - nose_post_check.py - fea_results/nose_post.json*

## 2026-11-10 (overflowed from plain_log 2026-11-14)

The builder checked the camera post in SOLIDWORKS and the two programs agree. Held flat, the post's first shake mode is 275 Hz there against 254 Hz in the repo's model. Held only at its six screws, which is nearer the truth, both give about 170 Hz. With the pod's weight on the dock a lower mode appears, somewhere between 110 and 160 Hz, and that one carries the Pixhawk. Strength is not a concern: at 10 g on every axis the camera post sees 1 MPa. SOLIDWORKS could not mesh the pod base because of a hair-thin face; that is fixed in the CAD.

**So what:** Bolting the dock is still right, but it does not put the Pixhawk clear of motor vibration by itself: hover is about 213 Hz and the pod mode sits below it, so every spool-up passes through it. The first vibration check is now a tap test with the dock bolted and the loaded pod latched on, then a Pixhawk vibration log at hover. If that confirms a low mode, the options are a seventh screw at the tail tab or a stiffer dock.

*Evidence: hardware/avionics_pod/SOLIDWORKS_CROSSCHECK.md - hardware/avionics_pod/ANALYSIS.md section 2 - hardware/avionics_pod/fea_results/nose_post_screws.json, pod_on_dock_screws.json - media/solidworks_*.png*

## 2026-11-11 (overflowed from plain_log 2026-11-14)

Calipers arrived, and the first session caught a drawing error before anything was printed. The builder measured the screw pattern on the target drone's top plate (same frame as the interceptor): 56.0 by 29.3 mm against 55.77 by 29.2 in the maker's drawing, so the avionics dock's four holes are right. A third reading, 25.05 mm at the nose, plus his photo showed the plate had been drawn back to front: the narrow pair of screws the camera post bolted to is at the rear. The post is redrawn to the real front screws, 5 mm further forward, on a tongue twice as thick.

**So what:** The camera post is printable again, and the corrected geometry is kinder than the mistaken one: more room to the pod, 8 mm or more outside the prop circles, props further out of the picture. One new weakness was found and fixed in the same pass: with its screws behind it the post nodded at 92 Hz, so the tongue went from 3 to 6 mm and the figure is 187 Hz. Still to check on the interceptor itself: the cable route, now that the slot is gone.

*Evidence: hardware/avionics_pod/README.md revision 5 - GAP_REVIEW.md - fea_results/nose_post*.json - nose_post_check.py - ADR-0135 addendum 2026-11-11*

## 2026-11-11 (overflowed from plain_log 2026-11-14)

Print plan for the avionics pod decided. The four flight parts (dock with camera post, camera plate, pod base, lid) go to CU's ITLL to be printed in Onyx, a nylon filled with chopped carbon fibre, at solid fill. The fit-check template is printed first in cheap PLA. If the ITLL can lay continuous fibre, it goes in the flat tongue under the camera post and nowhere else. Its price list is not public; at a sister lab's rate the whole order is about 15 dollars.

**So what:** Onyx buys heat margin for certain (it holds to about 145 C, PETG softens near 75) and about 10 percent in shake frequency, which is too little to plan around. The tap test on the printed parts still decides whether the mount is steady enough. Three questions go to ITLL staff before ordering: whether a personal project qualifies, the price, and whether fibre is offered.

*Evidence: hardware/avionics_pod/PRINT_ORDER.md - ADR-0136 - ITLL wiki (3D Printing FAQ, Submit a Request)*

## 2026-11-11 (overflowed from plain_log 2026-11-14)

Avionics pod folder cleaned to the current design only. Twelve superseded files are deleted (the plain dock, its template and the two lid-cradle camera parts as STL and STEP, two old assemblies, two old pictures) and the CAD script no longer writes them. The print files are now saved the way they sit on the printer bed. Two orientation notes in the print plan were wrong and are corrected: the lid prints as drawn (not upside down), and the camera plate's file had been saved tilted in flight position. Plan change: all four flight parts are printed in cheap PLA for a fit check before the Onyx order.

**So what:** The builder was one click from sending a lookalike file to the print shop. A new standing rule in the operating notes says a fabrication folder holds only current parts, and a test now fails if an old file reappears. The camera plate needs supports when printed; the other parts do not.

*Evidence: hardware/avionics_pod/README.md (Files in this folder); hardware/avionics_pod/PRINT_ORDER.md; .claude/ops.md (no superseded fabrication files); tests/test_avionics_pod_analysis.py*

## 2026-11-13 (overflowed from plain_log 2026-11-14)

PLA fit-check prints of the four pod parts arrived. The builder reports the dock's screw holes line up with the drone's top plate and the front hook spacing looks right. The parts came back with support material in many places, including the pod's side cable windows. The rear latch has not been tried yet.

**So what:** The hole pattern from the caliper session holds on a printed part. Still to check before ordering Onyx: the pod latched and screwed down at the rear, both boards seated, the camera plate between its cheeks, and where the wires come up. The Onyx request must say where supports are wanted (camera plate, pod base cable windows) and nowhere else.

*Evidence: builder report in session 2026-11-13 (no photo or measurement recorded); hardware/avionics_pod/PRINT_ORDER.md; hardware/avionics_pod/README.md (How the pod latches)*

## 2026-11-13 (overflowed from plain_log 2026-11-14)

Avionics pod revision 6: two more locating pins near the front of the dock. On the PLA fit print the builder found the front of the pod could slide side to side. The two original pins sit on one line across the pod, so their small clearance let the far end swing about 1 mm each way. The new pins sit between the front pair of dock screws and hold the nose sideways. Checked in CAD only: 0.25 mm side play at the new pins, and the pod still hinges down from under the hook without touching them.

**So what:** The Pixhawk rides in this pod and its orientation is calibrated to the frame, so the pod must seat in the same place every time. The dock and the pod base both changed and need reprinting to confirm the fix. Still open from the same fit check: support material fills the pod's rear cup and cable windows, and both need reshaping before the Onyx order.

*Evidence: hardware/avionics_pod/README.md (Revision 6); hardware/avionics_pod/pod.py PINS_FRONT; builder photo and report in session 2026-11-13*

## 2026-11-13 (overflowed from plain_log 2026-11-14)

Onyx order prepared for the four pod parts, revision 6 files. Fibre decision: continuous carbon fibre in the dock's flat base only (the part the camera post nods on), plain Onyx for the pod base, lid and camera plate. Two CU shops run Markforged printers: the Idea Forge lists an X7, which lays carbon, and the ITLL lists an Onyx Pro, which lays fibreglass only. About 58 g of parts, roughly 20 to 25 dollars at the quoted rates.

**So what:** Fibre only stiffens flat layers, so it pays in the dock's tongue and nowhere else on this pod. The order goes out with two known risks: the new front pins have not been print-checked, and the pod base still needs supports inside its rear cup and cable windows. Both can be fixed by hand on the printed part.

*Evidence: hardware/avionics_pod/PRINT_ORDER.md (The Onyx order); docs/decisions.md ADR-0136 addendum 2026-11-13*

## 2026-11-13 (overflowed from plain_log 2026-11-14)

Replacement Pi 5 brought up on the bench with the AI HAT+ and the AR0234 camera. Camera: works at 1920x1200 and 60 fps after installing Arducam's camera library; an AprilTag on a laptop screen decoded in 90 of 90 frames, also at 1 ms exposure. Hailo-8: the link was running at half speed; at full speed a stock nano detector does 431 frames/s on the chip, and the live camera-to-detection loop runs at the camera's 60 fps with 29 ms from frame start to result. Pixhawk over USB: settings unchanged. Not working: the Pixhawk link (later the same day traced to two swapped signal wires).

**So what:** Compute is no longer the limit for the camera-only seeker: a nano detector fits with a wide margin even at 1280x800 input (42 frames/s live), which doubles the pixels on a distant target over 640. What is missing is the trained seeker on the chip and proof it still sees small targets after 8-bit conversion. The Pixhawk cable is the one thing blocking a flight with the Pi.

*Evidence: runs/hailo_day1_20261113/README.md (benchmarks, live tests, camera and link probes); runs/dfc_native_res_20261113/README.md; configs/px4_6cmini/dumps/20261113_bench_new_pi.tsv*

## 2026-11-13 (overflowed from plain_log 2026-11-15)

First real drone detectors on the Hailo chip, scored on all 4,175 held-out images. The July model (YOLO11n) loses a quarter of its recall in 8-bit conversion (0.50 to 0.37), with or without the GPU doing the conversion. A yolov8n retrain on the same data converts almost cleanly: 0.53 before, 0.50 on the chip, at 319 frames/s in a single pass. It misses the pre-registered 5-point limit in one size bin only (targets of 64 px and up, down 8 points). Screen bench through the real camera, older build: 67 to 82% of frames hit at 26 to 49 px, 35 to 40% at 11 to 20 px. AOT data fetched: all 3,662 drone frames plus 8,000 negatives (28.6 GB). A 1280-input retrain is running.

**So what:** Architecture mattered more than conversion settings: the chip-friendly yolov8n now gives on the chip what the old model gave on a laptop, three times faster. What still limits it is the detector itself, which finds about half the test targets. The levers left are input size (the 1280 run), more air-to-air data, and above all footage of our own target through our own camera.

*Evidence: runs/hailo_drone_20261113/README.md (pre-registrations, results, screen bench); scripts/nn/fetch_aot_frames.py; data/aot/yolo_crops/stats.json; logs/nn_tier/train_v8n_color.log*

## 2026-11-13 (overflowed from plain_log 2026-11-15)

Pi-to-Pixhawk link is up. The cable's two signal wires were swapped: with the Pi's transmit pin switched to an input, the Pixhawk's data stream showed up on it. The builder swapped the wires and the Pi now reads the Pixhawk's firmware version (PX4 1.16), mode and health over the 3-pin serial socket at 921600. This corrects an earlier statement the same day that a swap was ruled out: that test left the Pi driving its transmit pin, which hid the incoming signal. The builder had suspected a swap.

**So what:** The new Pi can now command and log the aircraft again, with the AI HAT+ fitted. Scripts default to the new port (/dev/ttyAMA10). Not yet re-run on this Pi: the props-off offboard bench gate and the hover recorder. Lesson for the instrument: a pin that is being driven cannot be used to listen.

*Evidence: runs/link_ttyAMA10_20261113/fc_link_check.json; runs/hailo_day1_20261113/README.md (Pixhawk link, corrected)*

## 2026-11-13 (overflowed from plain_log 2026-11-15)

The interceptor has a flight recorder again, on the Pi. The Pixhawk's card slot is dead, so PX4 now sends its flight log down a cable and a Pi service writes it to the Pi's card, one file per flight. The same service starts the camera recording when the Pixhawk reports armed and stops it 5 s after disarm. Bench results, disarmed: over a USB cable the log is complete (40 KB/s, one 4-packet gap at start-up, none after) and the guidance link is untouched; over the existing serial cable about a third of the log is lost and the guidance link's attitude stream halves. The October failure (streaming accepted once, then refused) is explained and reproduced: the first client quit without sending stop. The offboard bench gate was re-run on the new Pi and passed.

**So what:** The rule that a kill needs logs from both aircraft can now be met, once a Pixhawk-to-Pi USB cable is fitted. Until then the Pi records over the serial cable and its logs have gaps. Not yet tested: a real arming (the video trigger has only seen a pretend signal), USB plugged into the Pi itself, and a log from an actual flight.

*Evidence: runs/fc_log_stream_20261113/README.md; docs/fc_logging_without_sd.md; ADR-0137; tests/test_ulog_stream_recorder.py (13 tests)*

## 2026-11-14 (overflowed from plain_log 2026-11-15)

QGroundControl can now reach the Pixhawk over Wi-Fi through the Pi, so the Pixhawk's USB cable can stay in the Pi for logging. The Pi's flight recorder passes the Pixhawk's messages to the PC and the PC's back; the flight-log packets stay on the Pi. Bench results with a script standing in for QGroundControl, disarmed: over USB all 1,122 settings downloaded in 0.7 s while a 60 s log recorded complete; over Wi-Fi through the Pi (still on the serial cable) the Pixhawk was found in 0.25 s and the settings took 5.3 s.

**So what:** No more swapping the USB cable between the PC and the Pi. The port has no password: anything on the same Wi-Fi can command the Pixhawk through it (GCS_PORT=0 turns it off). Not yet tested with QGroundControl itself.

*Evidence: runs/fc_log_stream_20261113/gcs_bridge/; docs/fc_logging_without_sd.md; ADR-0137 addendum 2026-11-14*

## 2026-11-14 (overflowed from plain_log 2026-11-18)

Target drone set up for its first flight, on the bench. Its sticks and switch channels already matched the interceptor. The mode switch is now: up = Position hold (ArduPilot calls it Loiter), middle = Altitude hold, down = Auto, which flies a route drawn in QGroundControl. The two-position switch arms and disarms; down is disarmed. Losing the radio link now brings it home in every mode. The board was still on settings sized for a 10-inch quad, so ArduPilot's documented first-flight setup for a 5-inch quad was written too. The flight controller turned out to be mounted backwards, like the interceptor's was; the board rotation is now set to 180 degrees and the attitude reading flipped as it should. All 66 settings read back after a reboot. The accelerometer is calibrated (QGroundControl's page stuck, so a small helper in the repo did it). Also today: the Pixhawk's USB cable went into the Pi and the interceptor's log is complete over it. Outdoors the GPS gave no fix; the cause was a stray strand of wire joining its two signal lines, so the board had only ever heard its own messages (including on 2026-10-13, when it was logged as detected). With the strand removed it has a 3D fix and 15 satellites.

**So what:** Left before the target can arm: the compass check fails (reading is 168 against a limit of 100, taken next to the laptop), so recalibrate it away from metal; and the props-off motor test, where motor A must be front-right of the real nose. One cross-check is open: the compass calibration says the GPS module faces backwards, which is only right if its arrow points at the tail.

*Evidence: ADR-0138; configs/target_kakute/dumps/20261114_*.tsv; configs/target_kakute/README.md section 6; docs/fc_logging_without_sd.md; runs/target_bench_20261114/*

## 2026-11-14 (overflowed from plain_log 2026-11-18)

The target drone's first flight ended in a crash, and the board's log explains it. It flew for 3.8 seconds in Position hold and reached 23 m before the builder cut the motors; it fell and hit the lawn battery first. The roll and pitch control loops were oscillating from lift-off. ArduPilot lets attitude control raise the motors to keep its grip, up to a cap of half the hover thrust it has been told. That figure had been set to 0.20 that morning; the log shows this drone really hovers at about 0.06. So the cap sat well above hover, and the drone climbed at up to 7.6 m/s while the stick and the height controller were both asking for down.

**So what:** No flight of the target until: damage is checked, the roll/pitch gains are halved, the hover figure and that cap are brought below the drone's real hover, Stabilize is back on the switch for first hops, and minimum throttle is shown on the ground to mean descent. Both candidate causes written before reading the log were wrong as stated; the hover figure was mine. The battery took the impact and is a fire risk.

*Evidence: runs/target_bench_20261114/README.md + crash_flight_timeline.txt; ADR-0138 addenda 5 and 6*

## 2026-11-14 (overflowed from plain_log 2026-11-18)

The fix for the target drone's runaway climb is on its board but not yet proven. The firmware may raise the motors to keep roll and pitch control even with the throttle stick at the bottom, up to a ceiling it will not let anyone set lower. What that ceiling means in motor signal depends on the motors' floor, so the floor was lowered from 15% to 10% (the logs show the motors running steadily there). Computed from the crash log, the ceiling drops from about 1.4 times the weight to about 0.7 times. Full top-end power is kept, at the builder's request; a first version that cut the motors' top instead was withdrawn the same day. The roll and pitch gains were halved, the documented response to the wobble that started it.

**So what:** Still no flight: a props-off bench check (the board fights you with the stick at the bottom; the motor average must stay under the hover point) comes first, then a low hop. The settings checker now rejects any file whose ceiling is above hover.

*Evidence: ADR-0138 addenda 7 and 8; configs/target_kakute/target.param + lint_param.py; runs/target_bench_20261114/README.md; scripts/bench/ap_thrust_ceiling_check.py*

## 2026-11-14 (overflowed from plain_log 2026-11-18)

The target drone flew again in the evening and the runaway climb did not come back. Roll and pitch were calm on the halved gains. A new fault showed in Position mode: the drone bounced up and down. The log shows the height controller pulsing the motors between idle and about 1400 several times a second. Its gains were still the firmware defaults, sized for a drone that hovers at half throttle; this one hovers at 8% (measured in this flight), so they were about 6 times too strong. ArduPilot's first-flight page says to scale them to the hover thrust, and that step had been skipped. They are now scaled and written to the board.

**So what:** Not yet flown with the new height gains. Next is a low hop to see whether Position mode holds height. In Position mode the stick in the middle holds height; below about 40% it descends. The measured hover point leaves the safety margin against the climb thinner than computed (the motors' ceiling is about 0.9 times the weight, not 0.7).

*Evidence: runs/target_flight2_20261114/README.md + height_loop_analysis.txt + hover_thrust_fit.txt; ADR-0138 addendum 9; configs/target_kakute/target.param*

## 2026-11-14 (overflowed from plain_log 2026-11-22)

The builder recalibrated the target drone's compass outdoors and flew a fifth time; he reports it improved again. That flight's log is empty on the card, so the three predictions written before it could not be checked against data. He now wants to fly a small pre-programmed course slowly. The board's route speed has been lowered from 10 m/s to 3 m/s for that first automatic flight.

**So what:** The 3 m/s is a temporary setting on the board only. The project's settings file still says 10 m/s, which is the speed the target exists to fly, and loading that file puts 10 back. The empty log means the storage card is suspect: wait a few seconds after disarming before unplugging the battery.

*Evidence: ADR-0138 addendum 12; board read-back WP_SPD 3.0; log list (log 21, 0 bytes)*

## 2026-11-14 (overflowed from plain_log 2026-11-22)

The USB-C connector came off the target drone's flight controller. USB was the only way to talk to that board from a computer. The builder pressed it back on and glued it; the connection now comes and goes. In one of the moments it held, a spare pair of solder pads on the board (T1/R1) was set up as a second way in, so a cheap USB-to-serial adapter can reach the board if the USB port fails for good. The drone itself still flies as configured, and its logs can be read by pulling the storage card.

**So what:** The glued port is not a repair yet: it connects only some of the time, which is what pins held by pressure do. Soldering the two data pins, or wiring an adapter to T1/R1, makes it dependable. Two temporary settings are still on the board: route speed 3 m/s and fast logging.

*Evidence: builder report 2026-11-14 night; ADR-0138 addenda 13 and 14; board read-back SERIAL1_PROTOCOL 2*

## 2026-11-15 (overflowed from plain_log 2026-11-22)

The target drone would not arm although the ground station showed it ready. Listening while the builder tried three times showed the same refusal each time: the board could not start its flight log. Battery, satellites and radio were all good. The board opens its log file only at the moment of arming, which is why nothing looked wrong beforehand. Asking the board to start a log without arming reproduced it: no new file, and the empty log from flight five was still empty. The six logs not yet on the PC were copied off, the storage card was reformatted over USB, and the same test then wrote an 8 MB log. The pre-arm checks pass.

**So what:** The drone should arm again; the builder confirms that, since no tool arms it. Why the card stopped is not known: power removed while a log was open fits, and so does a failing card, so if the message returns the card gets replaced. The route speed on the board had gone back to 10 m/s and is set to 3 again, and the course he uploaded carries its own 5 m/s setting that needs unticking before the first automatic flight.

*Evidence: runs/target_sdcard_20261115/README.md + arm_watch_20261115.txt; ADR-0138 addendum 15; board read-back WP_SPD 3*

## 2026-11-15 (overflowed from plain_log 2026-11-22)

The target drone flew its first automatic course: five waypoints drawn in the ground-station app, repeated 11 times, about 13 seconds a lap, with no errors in the log. It stayed within 0.26 m of where its controller wanted it and within 0.06 m in height. Top speed was only 1.75 m/s because the loop's sides are about 3 m long. Three predictions written before an earlier flight were checked: pitch wobble and height hold passed, and the level trim passed in roll and missed in pitch by a tenth of a degree. The builder also did two full-throttle climbs by hand: 18 m/s upward, 24 m high, about 5 g.

**So what:** The target can fly a pre-drawn route on its own, which is its job in an intercept test. What is not shown is speed: it must fly 9 m/s, and that needs sides of 40 m or more, so the next step is a bigger course at the field, stepping 3, 5, 7, 10 m/s. Three things from the climbs to settle first: the compass is disturbed at high motor current, the drone tumbles when throttle is cut to zero in manual mode, and the current sensor reads roughly double.

*Evidence: runs/target_flight6_20261115/README.md; ADR-0138 addendum 16; log copy on the PC (not in the repo)*

## 2026-11-15 (overflowed from plain_log 2026-11-22)

On its seventh flight the target drone began climbing by itself; the builder cut the motors and it fell from 5.8 m. The cause was written down as two candidates before the log was read, and the log settled it: the battery had been under 21.6 V for ten seconds, so the drone began its automatic return home. Away from home that starts with a climb toward 15 m and ignores the throttle stick. He pulled the throttle down, nothing happened, and he cut the motors three seconds in. The storage card was intact after all; the board had just not connected to it after the landing, and all three logs are copied. The flight lasted 8.3 minutes and included about 13 more automatic laps.

**So what:** This was the drone doing what it was set up to do, not a control fault, but a setting nobody had explained to the pilot is a hazard of its own. Proposed, his choice: make low battery mean land in place for yard flying, put height-hold in the middle switch position so getting out of return-home does not pass through manual throttle, and fly on a 6 minute timer. The drone needs a look-over after the fall before it flies again.

*Evidence: runs/target_flight7_20261115/README.md (predictions and result); ADR-0138 addenda 17 and 18; log 3 copy on the PC (not in the repo)*

## 2026-11-15 (overflowed from plain_log 2026-11-25)

First real pictures of our own target through our own camera. The Pi's camera sat on the ground and filmed the target's flight, and a new tool picked the drone out of the video by what moved against the empty-sky footage from before take-off: 484 frames with the drone boxed and 106 empty ones. I looked at 144 of the boxed frames and all 144 are the drone. The existing detectors, which have never seen this drone, were then scored on them with the prediction written first. The newer one found the drone in 69% of frames, as predicted, but also fired on 63% of the empty frames, nearly all on one paper lantern in the trees. Its larger-input version fired on every empty frame. The older ones are quiet and find the drone under half the time.

**So what:** No current detector is usable in a real place: the one that sees our drone also sees things that are not drones. Footage from the site is needed for both halves, and this session supplies the first of it. It cannot also be the exam: all of it is one flight on one morning at close range, with the drone always bigger than the hard case. The next step is a second filmed session on another day with the loop further away, kept aside as the test.

*Evidence: runs/own_target_20261115/README.md + existing_detectors.json + summary.json; scripts/nn/ground_video_labels.py; tests/test_ground_video_labels.py*

## 2026-11-18 (overflowed from plain_log 2026-11-25)

The builder asked whether the pod material choice and the power wiring had been checked against the 80 mph approach dash. They had not: the pod's vibration and heat sums were built around hover. Redone by hand: wind on the pod at 80 mph is about 4.7 N, less than the 16 N already checked, so wind does not drive the material; heat is still the solid reason for a carbon-filled nylon. On the wiring: all battery current passes through the power module (PM02), rated 60 A and 120 A for under a minute. The simulator's 80 mph take never asked for more than 1.4 times the aircraft's weight in thrust, so it is not a full-throttle dash; with air drag added (the simulator has none) my rough estimate is 30 to 50 A. A true full-throttle dash is the heavier case: the target drone, same motors and battery, logged about 86 A (uncalibrated sensor) while the battery sagged to 3.05 V per cell.

**So what:** Keep the power module and buy nothing. The 80 mph dash as simulated should sit inside its rating; a saturated full-throttle dash sits inside its one-minute limit with little margin, and there the battery sagging is the larger problem (below the land-by voltage, and a threat to the Pi's supply). A 2 to 3 second full-throttle punch with a fresh battery settles it. I first answered that the planned dash was 36 mph, from an older config; the builder corrected me.

*Evidence: docs/airframe_numbers.md section 6; hardware/avionics_pod/ANALYSIS.md section 5; runs/cinema_longrange_20261021/ (take hr5); runs/target_flight6_20261115/README.md; ADR-0132 addendum 2026-11-18*

## 2026-11-18 (overflowed from plain_log 2026-11-26)

Audit of how the flight program talks to the Pi and Pixhawk in automatic flight, read from the code and checked on the bench. The state machine and failsafes are solid in tests. But the program has never run on the real Pixhawk, its only live mode is the simulator's (it fires GO by itself, uses a fake target and arms on its own), a hung program would keep the last speed command flowing, and the target cue is read once at start so it is hundreds of metres stale by GO. On the bench, read-only: the Pi reaches the Pixhawk over its serial cable while the recorder uses USB; the board is limited to 12 m/s, returns home on radio loss even in automatic flight, and has a 457 m geofence. A new live cue link was built and tested over Wi-Fi: after 30 s of a made-up moving target the Pi's belief at the latch was 0.3 m from the truth, and a stale stream was refused.

**So what:** Nothing automatic should fly on the real aircraft until the guarded flight mode, the watchdog and a props-off rehearsal exist; they are being built now. The cue link's Pi half works; getting the target's GPS off the target still needs a radio path and your hands.

*Evidence: docs/interface_audit_2026-11-18.md; runs/fc_readonly_20261118/README.md; flight/cue_link.py; flight/tests/test_cue_link.py*


## 2026-11-18

Asked whether the sim needs air drag, I put drag into the fast sim and ran the 500 m dash about 6,000 times. Expected drag barely matters for hitting the target, but the aircraft never reaches 80 mph with it (about 67 mph), so that figure is a no-drag number. The sim's own vehicle model was climbing thousands of metres when held on its lean limit; that is repaired. The real finding was not drag: with a 10% error in the target's believed speed, the long dash arrives about 22 m off along the track, parks behind where it thinks the target is, and never sees it in 61% of runs. October's long-range runs had no speed error in the cue. An independent check of my geometry corrected two of my numbers and confirmed the cause.

**So what:** The long-range dash is only as good as the cue's speed estimate, and the aircraft has no way yet to search for a target that is not where it believes. Three things follow: measure the real cue's speed error on one straight fast leg, build a search on arrival (prototype under test), and stop reading the 80 mph video as a demonstrated capability.

*Evidence: isim/specs/approach_dash_drag_prereg_2026-11-18.md; docs/arrival_geometry_2026-11-18.md; docs/guidance_review_2026-11-18.md; runs/approach_dash_drag_20261118/*


## 2026-11-18

Second half of the day. The flight program gained a guarded flight mode with a radio arm permit, a props-off rehearsal mode that cannot arm, a watchdog that ends the command stream if the Pi program hangs, and a check of the board's limits before arming. The cue became the GO command: the target's GPS arrives live, the freshest five seconds are fitted, and the belief is locked at the instant of GO with the link delay taken out. A search along the believed track on arrival was built and tested in the fast sim, then everything was rerun with the flying camera, tag size and the board's real limits: at 20 degrees of camera tilt the search takes a straight target from 117 to 190 kills of 192. A weaving target is still rarely caught. A reader for the target's GPS over the control link and the transmitter's USB port was written from the published formats; it has not met the real transmitter.

**So what:** All of this is laptop-tested only. The props are on, so nothing has run on the real Pi and Pixhawk; that rehearsal is the next step once they are off. Two things need rulings: the tag placard is designed side-facing, which a chase from behind cannot read, and the rerun's 20 degree camera tilt disagrees with the +10 degrees ruled in September under different conditions.

*Evidence: isim/specs/flight_hardware_rerun_prereg_2026-11-18.md; isim/specs/arrival_search_prereg_2026-11-18.md; flight/tests/test_cue_go.py; runs/real_flight_driver_sih_20261118/README.md; docs/cue_over_control_link.md; docs/decisions.md ADR-0139*


## 2026-11-20

First assembly of the printed avionics pod. The four brass thread inserts for the Pi were melted into the pod base, the Pi's standoffs went in only a few turns, and all four stripped. Cause: my design. The holes were only 1 mm deeper than the inserts, so the plastic each insert pushed aside rose into its threads. The two other kinds of insert hole (camera plate, rear release) had the same fault and had not been used yet. All three are corrected in the drawing and the print files (pod revision 7), with a check that stops a shallow hole being exported again.

**So what:** The printed parts are not scrap: a hand drill brings them to the corrected depths. The M3 inserts to buy are 4 mm long or shorter, not the 5.7 mm I listed, and the rear release screw is 8 mm, not 10. No insert has been set in a corrected hole yet, so the fix is drawn and measured in the files, not proven on a part.

*Evidence: hardware/avionics_pod/README.md (revision 7 section); hardware/avionics_pod/pod.py insert_pocket_check; tests/test_avionics_pod_analysis.py*


## 2026-11-21

The interceptor is assembled with the new pod and nose camera mount, and both aircraft were weighed with their batteries: interceptor 930 g, target 620 g. The builder reports the mount is sturdy. The interceptor came out 130 g over the old parts estimate and 20 g under the 950 g ceiling the design was sized for. Knowing the target's weight also turns its 15 November full-throttle climb into a thrust reading: at least 0.79 kg per motor on a sagging, half-used pack, against the 1.5 kg assumed for a fresh one.

**So what:** On paper the interceptor has about 6.5 times its weight in thrust on a fresh pack, about 3.4 times on a tired one, and hovers for nearly 8 minutes, down from 10. Two things in the photos need attention before it flies: the GPS and compass unit sits on the lid directly over the Pi, and the radio receiver hangs loose by its wires near the propellers. The mount's stiffness is still a hand check; the tap test is owed.

*Evidence: docs/airframe_numbers.md §1; scripts/airframe_numbers.py --auw 930; runs/target_flight6_20261115/README.md; builder's photos and scale readings 2026-11-21 (not in the repo)*


## 2026-11-22

Bench check of the assembled interceptor, on battery, disarmed. The Pi was saving the Pixhawk's log over USB: a 108 second file opened with 93 data streams and about half a second missing, all while QGroundControl was connecting. The camera recorded 60 frames a second with none dropped, but the picture is upside down with the aircraft level: the nose camera is mounted connector-up. Asked to make the recorder robust, I pulled the Pixhawk cable in software: the old recorder crashed and was restarted, which in flight would also have stopped the video. Rewritten: a lost cable is handled in place, the video keeps running through it, a video that dies is restarted, and the recorder no longer takes the serial cable the flight program steers through.

**So what:** For the compass calibration: unplug the USB from the Pi, calibrate, plug it back, then run the one-line check and wait for GO (38 s on the bench). Still untested: a real arming, a cable pulled by hand, and the battery current sensor, which reads zero with the motors stopped. The video recorder now flips the picture; the flight program's camera reader does not yet, and must before any camera-guided flight.

*Evidence: runs/recorder_fault_test_20261122/ (scripts, outputs, stats, frames); docs/fc_logging_without_sd.md; tests/test_ulog_stream_recorder.py (27 tests); commits 2b20557, 758d74e*
