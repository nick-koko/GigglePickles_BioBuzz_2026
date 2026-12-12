# New-calibration practice review — log43

The two newest files are basic/detail streams of the same224.09s TeleOp session,26fed sequences. Correct calibrated settings are present: servo−2.690°, absolute−117.0507°, P0.43, Icap7°, KI0.15. Constant−0.5X remains; gradual compensationOFF. User reports visibly improved aim after calibration. Retain those values.

## Main remaining evidence

Integral correction never exceeds0.87° duringfeeding,0.94° across trusted tracking frames, versus allowed7°. Thirty logged nonzero integral resets:18sustained chassis motion,10target jumps,2sustained turret movement. Bench repeated zero holds and driving/shooting cycles are different operating conditions; capincrease alone cannot create fast accumulated correction.

Chassis-motion integral eligibility requires<=1in/s and<=3deg/s yaw. Controller also pauses for targetrate>3deg/s, moving commanded target or measured turret speed>10deg/s; clears on trust failures and large target changes. KI0.15 accumulates only0.45°/s at3° residual while fully eligible. P and bounded settled assist still operate under their respective conditions.

Examples: sequence25 at195.58s starts with roughly−3.55°mean error in first150ms, improving to−1.07°after700ms; integral peaks only0.34°. Sequence27 at219.0s improves from−1.90°to+0.02°after700ms. This supports reacquisition/settling error after travel. It does not identify ball release times or prove which balls miss.

## Time comparison

| Window | Mean absolute tracking error whilefeeding | Mean absolute encoder disagreement |
|---|---:|---:|
| 0–60s | 2.15° | 0.56° |
| 60–120s | 2.18° | 0.24° |
| 120–180s | 2.80° | 0.36° |
| 180–225s | 1.64° | 0.33° |

Late error is not monotonically larger: last45seconds average1.64°, first60seconds2.15°. Last trusted frame error0.04°. Sensors broadly agree and there is no fallback. These logs do not establish progressively growing encoder drift. External pose and release-direction observations are still needed to explain misses in the same field-X direction at both goals.

## Startup and next test

Startup measures center−5.253°and derives learned servo zero−7.943°from configured−2.690°. This existing learning behavior is separate from the entered physical encoder calibration; review its repeatability with controlled starts, not an automatic reason to undo calibration.

Next software experiment should target correction speed after driving, preserve calibrated zero/P/caps and start-only firing behavior, and change one parameter at a time. A modest KI0.15→0.30 trial is an option; neither this replay nor the bench proves closed-loop stability under load. Avoid carrying one global integral value through arbitrary angle changes, because the measured approach-dependent errors could then bias unrelated targets. No code was changed during this analysis.


## User-supplied physical endpoint — changes the main interpretation

User clarified the robot ended about5in toward positive fieldX from its position atPlay, with the same physical heading. Logged initial(54.178,8.750,−90.003°), final(45.838,8.300,−97.243°): reported−8.34X versus observed+5X, approximately13.34in disagreement, plus7.24°heading discrepancy. This external observation supports a significant full-run pose error, despite the shorter approximate straight-line test not proving drift.

The final controller error is only+0.041°, so the turret is following its computed command atthat instant. If physicalY isunchanged and the physical return estimate isaccurate, using actualendX59.178 and originalheading makes the final command point about6.7in positivefieldX beyond the logged aim atY58.5. That is a geometric example, not a measured ball trajectory. It demonstrates how a wrongpose can cause rightward aim even with correctly calibrated, settled turret feedback. This supersedes the earlier implication that faster integral alone could explain the progressive field-right misses. Keep the verified calibration; isolate localization input/pose transforms and physical reference. No code changes made.
