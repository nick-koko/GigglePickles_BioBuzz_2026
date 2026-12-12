# December 11 log review: detail 48, 49, 50

Read-only review of the six newest downloaded files. Sessions paired by session ID, not download suffix. No robot code changed.

## Session comparison

| Session | Duration | Fed sequences | Mean absolute turret error | 95th percentile | RPM above target >100 | RPM below target >100 |
|---|---:|---:|---:|---:|---:|---:|
| Autonomous | 24.88s | 4 | 2.17° | 4.43° | 4.3% | 3.5% |
| TeleOp after autonomous | 120.39s | 17 | 1.23° | 3.11° | 4.2% | 20.7% |
| Later standalone TeleOp | 214.78s | 21 | 3.00° | 4.70° | 1.6% | 17.8% |

Metrics use recorded feeding frames; percentages are sample fractions, not balls or scoring percentages. Different locations, ball loads, voltage and startup states confound comparisons. No scored-ball outcomes supplied.

## Turret and handoff

Autonomous startup resolved center −0.727° and learned servo zero −3.417°. The following TeleOp restored exactly that reference. Autonomous published pose (12.7624,94.6159,−2.253°); TeleOp started at (12.7631,94.6140,−2.269°). The logged handoff is consistent.

Standalone startup resolved center −5.161° and learned servo zero −7.851°, a 4.434° change from autonomous. Both encoders generally agree; the later run has a predominantly negative tracking residual, not clear monotonic drift. Startup repeatability deserves a controlled same-position/heading reinitialization test before map edits or a P increase. The learned offset change is a candidate contributor, not proof of cause.

## RPM and feed settings

Both TeleOps: target RPM constant through every fed sequence, tuning OFF, intake/transfer .40/.40, normal feeder .30; single-ball .60 observed in the handoff session. Recovery support .09 and running downward slew 6/s present. Turret P .43, integral cap 7°, constant Aim X −.5, elapsed correction OFF.

Previous detail47 overspeed >100 fraction was 12.9%, versus 4.2% and 1.6% in new TeleOps. Restricting to start count 4: 10.2% previously vs 5.3% and 1.7%; underspeed fractions 17.2% previously vs 23.0% and 24.7%. Recovery overshoot looks better, but deficits remain. This does not establish which specific physical ball missed.

Feeding minimum filtered voltage: handoff 11.44V; standalone 10.79V. Voltage can affect recovery; these logs alone do not isolate its causal effect. Recorded flower DOWN .60 differs from requested source default .65; UP .95.

## Long trigger waits

Approximate timings from sampled raw fire requests to first feeding; resolution is limited by log/loop intervals. Permission reasons are prioritized: a visible reason can hide simultaneous blockers. Reason durations are not independent counterfactual savings.

Two-minute TeleOp: sequence4 waited about 1.06s at 26.73s; sequence9 about 1.23s at 63.41s; sequence16 about 1.12s at 107.77s. A large live-map target decrease (roughly 3266–3291 down to 2992–3002 RPM) left the wheel overspeed after travel. At 63.80s it was 3171 RPM against 2992 with nearly stopped chassis; at 64.24s still 3129. Requested power was already applied (not slew-limited in the sampled stationary overspeed interval). Increasing slew rate again is unlikely to address that interval.

The entry band is ±100 RPM continuously for .05s. Recorded RPM often moves in ~42.86 RPM increments. Alternating +89/+132 or +93/+136 resets entry qualification. Preparation retention is ±125 RPM and can also cancel before feed.

Later standalone: RT at 186.523s, feed at 187.609s (~1.086s). Chassis mostly stationary, target ~3179 and RPM close. Turret target ~26.5° while measured angle oscillated from roughly 17° to 40°. Four preparations (IDs22–25) cancelled on aim excursions; ID26 fed. This was real tracking instability in the recorded feedback, not a changing map target.

Other held requests in standalone at 27.6s and 33.5s were blocked TOO_CLOSE and released without feeding. Start limit 30 inches; motion limits 12in/s and 15deg/s, motion settle 0s. First-ball settle .03s aligned or .12s maximum eligible opportunity; gate .05s, rounded up to subsequent loop. These waits stack and preparation may restart.

Recommended order for an authorized trial: (1) dedicated pre-feed overspeed rundown so RPM returns to the existing start band sooner; keep feed-time support separate; (2) readiness hysteresis/quantization-aware qualification, with an explicit accepted RPM range rather than removing readiness; (3) damp turret correction near a stationary target and validate startup repeatability before increasing P. Do not latch an early trigger target while driving. Preserve current committed feeds and held-RT retry behavior.

## Integrity and limitations

All sessions have SESSION_END; autonomous also publishes AUTON_HANDOFF. No dropped rows reported. This does not rule out an external connection issue that is not recorded. No independent physical endpoint measurements establish absolute odometry accuracy. Beam edges and tracked counts cannot prove actual ball quantity without observation. Some held-RT continuation feeds start with tracked count zero; do not interpret them as confirmed empty shots.

## Autonomous — per-sequence summary

| ID | Time | Position X,Y | Heading | Target RPM | Mean turret error signed | RPM error min / mean / max | Start count |
|---|---:|---|---:|---:|---:|---|---:|
| 1 | 1.24s | 54.18, 8.76 | -90.0° | 2985.0 | -0.33° | -114 / 17 / 144 | 0 |
| 2 | 8.39s | 35.21, 120.36 | 119.7° | 2945.0 | 2.53° | -116 / 20 / 98 | 4 |
| 3 | 12.43s | 34.91, 119.93 | 117.0° | 2945.0 | -0.34° | -74 / 15 / 98 | 4 |
| 4 | 21.19s | 34.30, 119.82 | 119.0° | 2945.0 | 2.79° | -74 / 43 / 141 | 3 |

## TeleOp after autonomous — per-sequence summary

| ID | Time | Position X,Y | Heading | Target RPM | Mean turret error signed | RPM error min / mean / max | Start count |
|---|---:|---|---:|---:|---:|---|---:|
| 1 | 4.87s | 45.89, 11.22 | -85.4° | 2992.3 | 0.45° | -164 / -1 / 136 | 4 |
| 2 | 10.11s | 92.51, 15.49 | -87.7° | 3047.3 | 0.10° | -219 / -40 / 124 | 4 |
| 3 | 18.66s | 68.46, 131.67 | 25.3° | 3003.9 | 0.29° | -175 / -22 / 82 | 4 |
| 4 | 27.80s | 79.49, 130.57 | 75.4° | 2996.5 | -0.53° | -168 / -3 / 89 | 3 |
| 5 | 32.82s | 41.41, 128.05 | 170.4° | 3016.2 | -1.31° | -188 / 33 / 70 | 1 |
| 6 | 40.68s | 42.01, 9.94 | -87.5° | 3018.9 | 2.32° | -190 / -7 / 110 | 4 |
| 7 | 49.60s | 44.64, 12.60 | -127.0° | 3024.1 | -1.18° | -153 / -3 / 233 | 4 |
| 8 | 55.73s | 38.62, 130.01 | 80.1° | 3038.9 | 0.21° | -210 / -11 / 133 | 4 |
| 9 | 64.64s | 78.61, 131.59 | 89.9° | 2992.3 | 0.86° | -164 / -14 / 93 | 4 |
| 10 | 73.38s | 43.58, 9.33 | 172.9° | 3021.4 | 0.93° | -193 / -28 / 107 | 4 |
| 11 | 79.42s | 40.47, 8.09 | 179.3° | 3049.1 | 0.00° | -178 / -9 / 79 | 4 |
| 12 | 82.77s | 52.60, 8.88 | 177.2° | 3017.3 | 0.85° | -103 / 31 / 111 | 1 |
| 13 | 89.88s | 58.21, 125.16 | 59.5° | 2981.0 | 0.29° | -195 / -26 / 105 | 4 |
| 14 | 96.01s | 39.68, 132.36 | -173.2° | 3032.8 | -1.44° | -204 / -23 / 96 | 4 |
| 15 | 102.32s | 75.14, 8.29 | -14.5° | 3040.8 | -0.29° | -169 / -7 / 131 | 4 |
| 16 | 108.88s | 48.48, 8.68 | 173.2° | 3001.9 | 0.96° | -173 / -11 / 84 | 4 |
| 17 | 116.55s | 39.42, 130.74 | 161.0° | 3044.0 | -1.13° | -173 / -49 / 85 | 3 |

## Later standalone TeleOp — per-sequence summary

| ID | Time | Position X,Y | Heading | Target RPM | Mean turret error signed | RPM error min / mean / max | Start count |
|---|---:|---|---:|---:|---:|---|---:|
| 1 | 6.75s | 90.34, 132.02 | 97.2° | 3087.8 | -3.59° | -173 / 1 / 84 | 2 |
| 2 | 15.65s | 96.58, 130.30 | 30.3° | 3131.0 | -1.96° | -174 / -44 / 83 | 4 |
| 3 | 22.97s | 109.25, 13.74 | -75.0° | 3214.4 | -2.54° | -214 / -18 / 86 | 4 |
| 5 | 24.37s | 109.29, 13.64 | -74.9° | 3210.6 | -0.45° | 4 / 43 / 89 | 0 |
| 6 | 42.78s | 28.81, 14.58 | -107.3° | 3048.3 | -0.95° | -177 / -16 / 123 | 4 |
| 7 | 59.92s | 14.92, 5.17 | 176.6° | 3266.3 | -4.47° | -223 / -25 / 77 | 4 |
| 8 | 74.26s | 18.20, 132.72 | -178.5° | 3224.1 | -2.23° | -181 / -6 / 76 | 3 |
| 9 | 82.80s | 12.44, 131.72 | 180.0° | 3202.6 | -3.81° | -203 / 1 / 55 | 2 |
| 10 | 94.53s | 23.60, 131.36 | 178.3° | 3134.6 | -4.33° | -220 / -22 / 80 | 4 |
| 11 | 95.94s | 23.61, 131.35 | 178.4° | 3134.5 | -3.31° | -6 / 38 / 80 | 0 |
| 12 | 105.39s | 90.89, 127.11 | 20.1° | 3013.8 | -3.66° | -142 / -23 / 72 | 4 |
| 13 | 106.72s | 90.89, 127.11 | 20.1° | 3013.8 | -3.10° | -14 / 38 / 72 | 0 |
| 14 | 116.42s | 90.26, 128.37 | 80.5° | 3034.3 | -3.12° | -206 / -17 / 94 | 4 |
| 15 | 117.68s | 90.25, 128.37 | 80.5° | 3033.8 | -3.15° | 9 / 48 / 95 | 0 |
| 16 | 130.61s | 34.11, 9.14 | -96.8° | 3068.0 | 0.35° | -197 / -34 / 103 | 4 |
| 17 | 145.21s | 30.20, 11.12 | -99.2° | 3074.3 | -2.57° | -203 / -34 / 97 | 4 |
| 18 | 157.36s | 40.77, 133.79 | 89.7° | 3039.5 | -3.67° | -168 / -20 / 89 | 3 |
| 20 | 170.26s | 40.72, 131.31 | 77.4° | 3016.0 | -2.56° | -145 / -5 / 113 | 3 |
| 21 | 177.83s | 96.53, 124.81 | 18.7° | 3048.4 | -2.94° | -134 / 16 / 123 | 3 |
| 26 | 187.61s | 100.85, 11.02 | -73.8° | 3179.0 | -3.31° | -222 / -33 / 78 | 3 |
| 27 | 208.35s | 87.53, 16.53 | -8.2° | 2992.3 | -3.28° | -164 / -22 / 93 | 4 |
