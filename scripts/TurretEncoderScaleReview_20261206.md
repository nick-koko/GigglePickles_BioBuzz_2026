# Turret analog conversion review after log 22

Reviewed logs shot_detail (20), (21), and (22) from Downloads. No turret calibration constants or trust limits were changed by this review.

## Evidence

Within the unsaturated ramp, linear fits of raw analog voltage against quadrature-derived expected encoder phase give:

| Run | Samples | Fitted voltage per cycle | Fit residual RMS |
|---|---:|---:|---:|
| 20 | 348 | 3.3062 V | 0.0017 V |
| 21 | 501 | 3.3111 V | 0.0042 V |
| 22 | 317 | 3.3133 V | 0.0065 V |

The source uses ABSOLUTE_MAX_VOLTAGE=3.255. Filtering: periodic SAMPLE, turret READY, absolute sensed turret velocity at most5 deg/s, expected phase20-320 degrees, raw voltage0.1-3.15V. Fit an intercept and slope, then multiply slope by360. This is a relative analog-versus-quadrature model fit, not an independent measurement of physical zero or definitive identification of which hardware scale is wrong.

Run22 also contains a plateau around3.251-3.252V at the upper analog range. During volley7, voltage is3.252V at measured quadrature angles84.31,84.70 and85.09 degrees. The analog reading is not resolving that movement. Observations are consistent with clipping/deadband/saturation around the rail; the precise electrical or sensor cause is unproven.

A simple3.31V conversion with a zero-preserving offset improves predicted typical disagreement in most regions, but replay predicts run22 maximum feeding disagreement increasing from2.322 to3.652 degrees at the plateau. Therefore the scale-only calibration candidate was removed before completion. ABSOLUTE_MAX_VOLTAGE remains3.255 and ABSOLUTE_TURRET_OFFSET_DEGREES remains-117.0.

## Software delivered

- Signed analog-minus-quadrature disagreement is now logged directly in normal Pickles2026Teleop CSVs.
- INTEGRAL_MAX_ENCODER_DISAGREEMENT_DEGREES is exposed in Panels/CONFIG with the existing2.0-degree default. No guard was relaxed.
- Shooter power request before final slew, actual applied power, slew-limited status and active up-slew are available in the normal CSV, without added hardware reads.
- Feeding power-rise trial is6.0/s for the opted-in TeleOp RPM-assist mode, with running up/down3.0/3.0 and autonomous defaults retained.

## Next evidence

Continue normal practice and compare signed disagreement versus angle and raw voltage, especially near-85 and+80 to+85 degrees and near the voltage plateau. Repeat a known stationary position with different chassis headings if practical, so turret angle changes while shot-map position stays similar. Physical zero and a controlled encoder ramp/reference check are still needed before changing the conversion scale or applying a rail-aware/nonlinear model. A wider trust limit alone would conceal rather than characterize the observed disagreement.
