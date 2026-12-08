# Goal-edge and RPM consistency review

This records the aim-only review before the later RPM smoothing request. Current combined settings and validation are in `scripts/ShotTrial_20261206.md`.

User requested picture-based aim trials and explicitly approved this basis. These changes are unmeasured; this report does not infer scores from artwork.

## Selected position

Robot(112.0902,129.8062):nominal distance69.365675in; RPM3183.130710. Original target(57.345239,84.000000). Trial target(52.612243,84.000000), a4.732996in left shift. The larger shift replaces the earlier tentative2in estimate because the new guide must be satisfied in both mirrored halves. RPM and feed powers remain unchanged.

## Aim trial

An approximate picture-based corridor is X52..63 at cross-sections Y54(lower) andY92(upper). It lies inside the illustrated red openings. It is not measured wall/ball clearance or an official goal-opening dimension. Each shared targetX is clamped only if its bearing crosses outside that corridor in either mirrored pose.92 previous active anchors plus the user-selected extra position were examined;17 visual adjustments are active, producing93 anchors. All186 mirrored anchor bearings pass the guide. The largest targetX shift is-12.9306in; another is+9.2475in. These large changes are experimental and are not hidden as measured successes.

The original ledger remains intact. `python3 scripts/build_goal_visual_trial_2026.py --disable` restores its original generated points and refreshes the page. The new helper is idempotent and does not accumulate shifts. Autonomous fixed settings and X-only aim lookup do not use this TeleOp position trial.

The guide does not constrain all interpolated/free-space lookups, and a2D ray inside a drawn opening does not establish the real ballistic trajectory. The visualizer now continues the ray beyond the aim-reference marker, labels unmeasured trial provenance and offers an all-bearings overlay.

## RPM values worth a controlled retest (not edited)

Non-monotonic distance rows can be real tuning observations, or a mixture of poses/battery/control changes in a distance-only map. These jumps are suspicious enough to review, not proof that a particular row is wrong. Keep RPM fixed while testing the large aim changes first.

| Distance interval(in) | Current RPM | Change | Provenance |
|---|---|---:|---|
| 44.332 → 46.472 | 3049.7 → 2915.4 | -134.3 | 20261206_130746_133 log22 seq 9; operator +50 RPM from 2999.70970601159  / deliberate 20261205_010635_544 left note 15, log seq 15; accepted base RPM  |
| 51.691 → 52.224 | 2999.9 → 2951.9 | -48.0 | 20261206_143018_306 log24 seq 3; operator +40 RPM from 2959.889989851205  / practice 20261204_212526_024 observation 14, log seq 14; user delta +25 from 2926.912223  |
| 58.100 → 58.743 | 3163.8 → 3114.6 | -49.3 | 20261206_155116_258 log27 physical volley6, log seq8; user +70 RPM / deliberate 20261205_010234_278 right note 10, log seq 10; accepted base RPM  |
| 60.771 → 61.413 | 3165.5 → 3115.0 | -50.5 | 20261206_130746_133 log22 seq 4; operator +62.5 RPM from 3103.0019864844908  / practice 20261205_002328_267 observation 19, log seq 23; user delta -10 from 3125.000000  |
| 73.514 → 74.312 | 3232.4 → 3185.0 | -47.4 | practice 20261204_212526_024 observation 10, log seq 10; user delta +33 from 3199.360974  / practice 20261204_204636_694 observation 9, log seq 11; user delta -15 from 3200.000000  |

The58.100in peak includes the most recent explicit+70RPM correction. The51.691in row includes the prior explicit+40RPM correction; do not silently average them away. The queried69.366in position itself lies on a smooth3174.9→3186.2RPM segment and does not stand out as an RPM discontinuity.

## Validation

PositionAimTable2026Test219 and ShotTable2026Test200 checks passed after compilation. Eleven builder tests, three picture-trial tests and five explorer tests passed, including cross-language Java parity. The picture-trial tests check both halves of every active anchor and exact rollback of original points. No rendered browser preview was available through the local-file-restricted browser surface.
