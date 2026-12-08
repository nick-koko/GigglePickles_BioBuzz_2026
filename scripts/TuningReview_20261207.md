# Tuning review — December 7, 2026

Source: `/Users/iansiple/Downloads/shot_detail (28).csv`; session `20261207_173350_147_Pickles2026Teleop_4f602cdf`. Active OpMode Pickles2026Teleop. 19m12s, 58 requested/fed volleys, all ended FEED_TIMER_COMPLETE. No dropped match/detail rows reported. No robot source or calibration edits made for this review.

## Selected successful settings

Operator confirmed the increments of TUNING_RESET_REQUEST_ID marked successful settings. CAPTURE_REQUEST_ID stayed0; no SHOT_MAP_KEEP events exist. The immediately preceding completed volleys below are recovered candidates, not actual recorder captures. Original failed/intermediate trials must not all be imported as successful. Operator reports four physical balls in all but one three-ball volley; exact three-ball ID remains unknown.

| Reset | Volley | Robot X | Robot Y | Heading ° | RPM | Final aim X | Final aim Y | Intake / transfer / feeder |
|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 1 | 1 | 38.616 | 8.923 | -88.8 | 3052.4 | 60.138 | 58.500 | 0.40 / 0.40 / 0.30 |
| 2 | 2 | 77.459 | 12.557 | -98.8 | 2992.3 | 53.455 | 58.500 | 0.40 / 0.40 / 0.30 |
| 3 | 3 | 53.720 | 10.465 | -150.0 | 2992.3 | 59.621 | 58.500 | 0.40 / 0.40 / 0.30 |
| 4 | 5 | 43.843 | 8.451 | -167.5 | 3043.5 | 60.768 | 58.500 | 0.40 / 0.40 / 0.30 |
| 5 | 16 | 33.012 | 9.167 | -169.9 | 3100.0 | 60.547 | 58.500 | 0.40 / 0.40 / 0.40 |
| 6 | 23 | 26.613 | 8.688 | -170.5 | 3150.0 | 62.074 | 58.500 | 0.40 / 0.40 / 0.30 |
| 7 | 32 | 20.119 | 8.716 | -176.4 | 3180.0 | 63.225 | 58.500 | 0.40 / 0.40 / 0.30 |
| 8 | 35 | 14.951 | 9.479 | 176.8 | 3211.5 | 62.896 | 58.500 | 0.40 / 0.40 / 0.30 |
| 9 | 54 | 10.339 | 10.982 | 167.4 | 3275.0 | 80.000 | 58.500 | 0.40 / 0.40 / 0.30 |
| 10 | 58 | 6.534 | 14.571 | -108.2 | 3275.0 | 100.000 | 58.500 | 0.40 / 0.40 / 0.60 |

## Feed speed evidence

Intake and transfer were0.40 throughout all58 volleys. Actual selected feeder0.40 occurs only in volleys10–16. Rounded profile counts: {0.3: 50, 0.4: 7, 0.6: 1}. These are requested setPower fractions in the existing encoder-regulated mode, not measured roller surface speed.

The most comparable same-position/3100RPM trials are8–9 atfeeder0.30 and14–16 atfeeder0.40, all intake/transfer0.40. For these limited groups, median RPM deficit is14.3 in both. P95 deficit rises100.0->142.9RPM; time below target by>100RPM rises6.1%->8.5%; time above target by>100 rises3.0%->19.1%. Battery differs12.46V->12.38V, counts/physical ball condition are unconfirmed, and only2 vs3 trials exist. This does not establish0.40 as more repeatable in flywheel speed. Operator visual preference for trajectory/feeding remains valuable independent evidence.

At this spot, four shooter-beam clear edges occur near0.18/0.34/0.47/0.60s forvolley8 and0.20/0.37/0.52/0.64s for9. Feeder0.40 generally moves the first passage earlier (~0.14–0.18s vs~0.18–0.20s); final passage~0.57–0.63s is comparable. Some volleys show5 clear edges, so beam transitions cannot be counted as exact launches.

## Turret and heading

Feeding SAMPLE rows n=922: median absolute target-minus-measured error0.323°, P951.602°, max3.068°. Maximum encoder disagreement0.895°. No basis here to raise currentP0.32. This is controller tracking agreement, not camera-measured physical shot accuracy.

Successful corner candidates54 and58 use targetsX80 and100 respectively, although the previous automatic target is near63. Position changed from(10.339,10.982) to(6.534,14.571), about5.23in, while heading changed~84°. They are NOT a clean same-position rotation test. TargetX cannot be compared alone when referenceY and robot geometry matter; these are virtual aim coordinates, not proof that a ball lands at that field point. A large20in difference warrants a controlled same-wheelbase-center rotation test before fitting a smooth heading-independent map. It could be genuine pose-dependent ballistics or reference/calibration, not demonstrated turret control error.

## Intake count findings

Start counts are4 exceptvolley2 (2) and58 (1). User physical observation overrides these untrusted estimates. Involley58 the countstays1 from1136.359s; from1137.786s masks14 (middle-high/low/entry blocked, shooter clear) and6 dominate. Shooter brief re-blocks near1141.387/1141.886/1142.581s last only~30–60ms. Recovery uses a top-down continuously-blocked prefix, so the absent top beam prevents raising count despite the three lower beams. Middle-high edge remains unarmed. Intake remains enabled until a manual STOP at1142.581s. Before58 no reverse events explain this. At58, the mistaken count1 selects feeder0.60, changing the test conditions.

Five count-to4 events occur with a current beam gap:310.205/345.721/733.341/793.739/933.924s. They occur~35–73ms after entry becomes blocked while lower occupied states were already latched. These can be legitimate fourth arrivals or an overlapping/rebounding third ball; the log cannot identify which was the operator-reported3->4 falsecount. The recovery_reason column is retained from the last recovery and is NOT proof a new recovery caused each transition. Track actual BALL_COUNT_RECOVERY events separately.

## Recommended next changes (not applied)

1. Keep turretP0.32 and measured+1.5in forward pivot. Repeat one fixed wheelbase-center pose at two headings before importing very different corner targets.
2. Fix intake recovery to consider latched confirmed upper occupancy plus sustained lower-beam evidence when top beam clears, with strict anti-double-count rules. Give fourth-ball entry its own confirmation/rearm guard rather than globally reducing recovery delays. Replay this trace and test one/two/three/four physical balls. Longer debounce alone does not fix both overcount and undercount.
3. Temporarily suppress automatic one-ball feeder0.60 when inventory confidence is poor, or use a fixed feeder during controlled calibration. Otherwise a count error changes feeding while tuningRPM/aim.
4. Trial0.40/0.40/0.40 as the operator-preferred feed profile in matched repeat tests, keeping targets fixed, but do not claim this log proves superiorRPM recovery. Do not globally raise boost/P: same-settingRPM shows both dips and overshoot.
5. Use CAPTURE_REQUEST_ID for kept points next session. RESET only resumes following. Provide clear success feedback and separate reset/capture status. Import only selected successful calibration after resolving the corner ambiguity; raw captured finals must be normalized against current bonus/blend/region transforms.

RPM remains held across every feeding volley; each sequence-start-to-feed delay is about0.071–0.139s (median0.088s). This is gate preparation only, not total RT-to-feed latency. The detail sample rate (~15–17 samples per1s feed) and encoder speed quantization do not support assigning an exact releaseRPM to every individual ball. Battery decreased through the session (~12.63V first feed to11.90V last).
