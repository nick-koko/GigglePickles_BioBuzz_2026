# Robot orientation and shot repeatability review

Sources: Downloads shot_detail (29), (31), (32). Downloads (30) and (31) are byte-identical; count only one session. Fifty fed sequences total (15+17+18). Operator outcomes uniquely matched only for 29 and 32. Session31 has 15 outcome notes versus17 fed sequences: do not assign success/miss labels individually. Latest32 volley11 moving excluded from calibration and orientation-bin comparison. No production code changes in this analysis.

Method: use SHOT_START position and SHOT_FEED_START angle; deduplicate active-feed rows by loop_index. Early aim error is mean wrapped(target-measured) in first350ms after feed starts, limited to sampled feeding rows. RPM SD is within-volley measured-minus-commanded variation during first1s of feeding, not a launch velocity measurement. Controller turret angles are used below; they are not Pedro chassis headings or front-relative angles. Bins deliberately compare <-45 versus center +/-30; other angles are omitted from that comparison. Sensor samples, not launches, define windows; no claim exact release alignment.

## Aim orientation signal

| Session | Controller angle below -45: early signed error (volleys) | Controller center +/-30: early signed error (volleys) |
|---|---:|---:|
|29|+1.27 degrees (7)|+2.97 degrees (5)|
|31|-3.40 degrees (9)|-0.05 degrees (4)|
|32|-3.78 degrees (6)|-1.46 degrees (6)|

There is a repeatable negative-angle residual in latest31/32. It is an observed orientation-dependent feedback/tracking effect, not proof the ball feed path caused it. A3degree physical aiming difference at50in corresponds to about2.6in sideways if all other geometry is fixed. Per-session sign changes make a universal correction premature.

Startup summaries differ: resolved center29 +3.270deg,31 -2.100deg,32 -3.221deg; learned servo zero29 -0.467deg,31 -5.837deg,32 -6.958deg. These values can legitimately adapt between starts; they are not independent proof of calibration failure or absolute aim truth. Review startup/reference/encoder agreement and stationary repeatability before encoding the differences into the position map.

## Nearby comparisons and counterexamples

- Same-session29 shots3/9: robot centers1.92in apart, headings -129/-34deg, controller target about+11/-82deg. Operator3:3/3 but high;9:3/4 with second high and fourth low. Supports testing orientation; targets3086/3047RPM, load and wheel recovery differ, so does not isolate orientation. Mean feeding aim error+2.0/+1.2deg; RPM SD98/109RPM.
- Same-session29 shots8/13: centers1.66in apart, heading -21/-98deg, turret about-86/-11deg.8:3/4 with second low;13:5/5 good. Targets3004/2992RPM, fifth-ball feed/load different. Plausible orientation/feed sensitivity, not a correction fit.
- Same-session29 shots3/4: centers2.28in apart, chassis about97deg apart.3:3/3 high;4:4/4 good. Rotation does not always produce misses.
- Latest32 shots3/16: centers2.85in apart, headings70/117deg, controller about+46/-1deg. Both made all(4/4,5/5), but16 needed-2fieldX and3 lastball low. This is not a simple orientation-to-score relationship; aim bias, map request, load and feed repeatability remain separate.
- Same-session31 shots4/5: centers0.89in apart, heading -132/-90deg. Early measured aim errors -1.4/-1.1deg, so not every large rotation changes tracking error. Outcomes cannot be assigned confidently.

## RPM/feed evidence

Across latest31 multi-ball volleys, mean within-volley RPM SD is about89RPM at negativeangles vs86RPM nearcenter. Latest32 about96 vs88RPM. These small uncontrolled differences do not justify an orientation RPM bonus. Low and high balls occur inside one stationary orientation, e.g.32 shot7 firstlow/fourthhigh, shot8 secondhigh,29 shot9 secondhigh/fourthlow. Orientation may affect ball seating/contact but cannot alone explain alternating trajectories within an unchanged angle.

Measured motor speed near upstream beam clear is not exact exit speed, and post-contact RPM dips can be a consequence rather than the cause of a ball release. Inventories, one-ball bonus, voltage, map revisions and robot/pivot positions differ across these practice sessions. Chassis-center proximity is not identical pivot geometry: pivot is1.5in forward and already transformed by heading. Do not infer initial ball load or launched count solely from tracked count/beam transitions.

## Recommended next step

Do not add an orientation RPM or field-X correction from this batch. First controlled test: one marked chassis-center position; chassis headings90deg apart within turret reach; identical selected feed powers0.4/0.4/0.3, known four-ball loads and fixed requested RPM; correct aiming geometry still follows the measured pivot offset. Alternate A/B/A/B, three volleys per angle minimum, with the same startup session and narrow battery range. Record outcomes and ball order; repeat a subset after reinitialization. Note actual targetX/Y and measured turret angle, since holding heading fixed does not hold the target map across locations.

If measured aim bias repeats, calibrate turret servo/encoder mapping or bounded feedback correction before revising position aims. If launch height still shifts with angle at matched measured RPM and settled aim, add a separate bounded turret-relative-angle RPM/feed compensation layer, supported by repeated trials, rather than distorting spatial points. If height alternates within the same angle, prioritize feeding/recovery/ball-contact repeatability.

## User-approved immediate software trial

Implemented a bounded, sign-aware negative-angle servo feedback assist in Pickles2026Teleop. ENABLE_NEGATIVE_ANGLE_ASSIST=true; gain0.25; max1degree; anglefade-45..-75; error must be negative beyond1degree. Trusted stationary tracking only, ramps2deg/s, existing totaltrim/travel bounds and integral antiwindup include assist. Opposite error does not receive a fixed correction. Autonomous/default callers opt out. This addresses observed feedback residual without rewriting map targets or inventing orientation RPM calibration. Telemetry and basic/detail turret_angle_assist_deg expose requested additionaltrim; existing applied totaltrim and limit flags identify saturation. Panels TurretSubsystem2026 switch false disables it. Build,3672turret,174logging,201shotintegration and9converter checks pass. No on-robot improvement claim until new trials.
