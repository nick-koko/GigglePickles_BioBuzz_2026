# Detail51 / match14 — turret and endpoint localization review

Session `20261211_204331_178_Pickles2026Teleop_773fddbf`, 271.87s (4min32s), 13 fed sequences. Read-only analysis; no robot-code changes.

## Confirmed active configuration

Turret P0.43, calibrated servo zero−2.69/absolute−117.0507, Icap7. New feedback smoothing OFF; logged damping0. Recent X94.8/X86.937/upper61.8726 aim additions OFF. Constant AimX−0.5 retained; elapsed correction OFF. Prediction gentleON with translation lookahead.06s. Pre-shot rundown and RPM hysteresis ON. One CONFIG snapshot, no recorded configuration updates.

## End-position comparison

| Quantity | Physical estimate | Last valid logged pose | Difference |
|---|---:|---:|---:|
| X |54.178 |33.9925 |−20.1855in |
| Y |8.75 |27.6090 |+18.8590in |
| Heading |180° |160.5136° |−19.4864° |

User estimates position within6in of the autonomous start, heading180° (corrected from earlier “facing right”). Center/reference assumptions and heading are not independent precision measurements. Nominal position mismatch27.62in; even6in positional uncertainty leaves a substantial discrepancy. Last stationary cluster from267s onward has X33.9917..33.9938/Y27.6082..27.6142/H160.4725..160.5215. This is a stable logged endpoint, not a momentary stop artifact.

The final detail frame at271.8435s has raw quad0/analog0 while shutdown occurs; excluded from turret metrics. It reports an artificial69° error and must not be called sudden turret drift. Last valid sample271.7676s.

## Turret tracking

Mean absolute feeding error 1.280°; 95th percentile 2.513°. Last valid error−1.247°, signed analog-minus-quad disagreement+0.715°. Startup learned servo zero−4.729947 stays unchanged through READY. All5817 READY detail rows retain quadrature status; no latched fallback or mid-run recalibration.

Early versus late error is not monotonically increasing: feeding0–60s meanabs1.21°,60–120s0.20°,180–240s2.03°,240–end1.29°. Different angles/positions confound those window comparisons. Final target66.75° / measured67.98° is a small tracking residual. Encoder agreement does not independently prove the encoder assembly has not slipped relative to the physical shooting axis; a physical zero mark is needed to test that.

## Why a rightward miss is plausible

Conditional illustration only: place the physical wheelbase pose at(54.178,8.75,180°), pivot1.5in forward. Retain final logged target(60.6755,58.5). Required field bearing80.87°; turret measured67.98° with physical heading180° implies field bearing67.98°, roughly12.9° too far toward+X for the lower goal. A straight bearing line crosses targetY atX72.80 instead of60.68 (~12.1in right). This is not a ball-flight model or a measured miss distance. Position and heading estimation errors partly oppose each other here; correcting only one cannot be guessed from that miss alone.

## Reset / integrity checks

No malformed rows, dropped rows, missing session end or incomplete volley termination. All13 sequence ends FEED_TIMER_COMPLETE. TeleOp has a GP2Back pose reset to(8.5,57.15,0°), but logs contain no clear matching teleport; closest recorded pose0.56in from that location does not prove a reset. Reset-button input and raw Pinpoint status/pod counts are not logged, so cannot rule out every unrecorded reset/device event. Largest sampled displacement13.13in over.170s, with motion up to88.47in/s and301.09deg/s; no clear instantaneous discontinuity establishes a reset. Smooth numerical motion does not certify correct physical motion.

## Interpretation / next checks

Chassis localization/reference mismatch is the leading explanation given the physical endpoint estimate. Small turret tracking error cannot establish correct field aim when chassis pose/heading is wrong. Do not move the aim map or raise turretP based only on these misses. Previously loose pod is relevant history, not proof of the current cause.

Inspect both pod mounts, wheel hubs/contact and rigid Pinpoint/chassis mounting first. Then mark the wheelbase center and exact physical facing direction. Log a stationary hold, a taped360° turn returning exactly to its mark, and separately straight24–48in out-and-back runs. Record physical endpoint and displayed heading at each pause. Compare immediate post-turn translation/heading error versus translation-only accumulation. Keep current settings for diagnosis. Add raw Pinpoint status/pose/pod distances and explicit reset events only if a code-logging change is requested.

## Per-fed-sequence turret data

| ID |Time s|Robot X,Y|Heading|Mean error°|Min/max error°|Mean encoder disagreement°|
|---|---:|---|---:|---:|---|---:|
|1|8.57|37.91, 9.19|-124.08|0.28|0.14 / 0.43|-0.53|
|2|21.35|71.25, 10.42|-95.28|-1.52|-1.85 / -1.33|-0.36|
|3|34.26|66.08, 130.31|85.87|-1.05|-1.28 / -0.78|-0.62|
|4|47.47|86.89, 131.12|88.06|-2.47|-2.70 / -2.15|-0.98|
|5|58.56|87.29, 12.59|-91.52|-0.46|-1.82 / 0.57|0.29|
|6|72.35|30.22, 10.64|175.96|-0.20|-0.80 / 0.03|0.74|
|7|89.31|68.82, 129.16|83.10|-0.18|-0.37 / -0.01|-0.27|
|8|221.10|87.06, 130.90|65.42|-1.87|-2.11 / -1.62|-0.34|
|9|234.85|34.31, 24.58|-119.71|-2.37|-2.91 / -1.92|-0.34|
|10|236.08|34.31, 24.60|-119.69|-1.85|-1.93 / -1.78|-0.40|
|11|249.12|32.17, 29.01|-113.77|-1.05|-1.18 / -0.94|-0.61|
|12|267.01|33.99, 27.61|160.52|-1.63|-2.04 / -1.22|0.73|
|13|268.22|33.99, 27.61|160.48|-1.23|-1.24 / -1.22|0.73|
