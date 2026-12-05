# Shared shot table and TeleOp tuning

## Two independent calibration inputs

`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/shot/ShotTable.java` holds both maps:

| Map | Input | Outputs |
| --- | --- | --- |
| `AIM_POINTS` | Robot field X, inches | Target field X, inches |
| `SHOTS` | Existing nominal goal distance, inches | Flywheel RPM, shooting intake/transfer/feeder power fractions |

Both field halves use the same rows. TeleOp still selects the appropriate near/far target Y. Distance retains the existing physical reference (`FLOWER_CENTER_X` and `RPM_REFERENCE_Y_BELOW/ABOVE`) so tuning aim X never changes RPM distance. Confirm symmetric performance on both halves rather than assuming it from the math. A robot at the same X but a different Y can use the same aim X and a different distance/RPM/feed profile.

Between rows, values interpolate linearly. Outside the measured rows, each map holds its nearest endpoint and reports that in the focused telemetry; it does not extrapolate. Existing shooting-range limits still determine feed permission independently. A single row holds one constant setting; use at least two measured rows for a varying map.

`ShotTable.ENABLED` controls TeleOp; `TUNING_MODE` is false by default. See the selected-calibration section below for provenance and exclusions. Disabled or empty maps retain the existing TeleOp regression/aim/feed behavior; one map can be populated before the other. The older optional `ShotCalibrationTable2026` remains as a fallback for existing callers. A populated new distance map takes precedence over it. Autonomous has its own opt-in described below. Stationary experiment profiles and normal collection speeds remain independent.

## Autonomous

`CloseShootingAlone`, `CloseWithPartner`, `FarWithPartner`, `CloseShootingAloneWithTurret`, and `CloseWithPartnerWithTurret` each have `USE_SHOT_MAP`. The current turret versions enable it; the original versions default to **false**. It uses the same `ShotTable.SHOTS` RPM and shooting feed powers as TeleOp; the turret autos also use the shared aim-X rows and near/far aim Y. No second copy of calibration rows is needed. `ShotTable.ENABLED`, manual `TUNING_MODE`, driver RPM trim, and TeleOp moving-RPM compensation do not control autonomous map selection.

| `USE_SHOT_MAP` | `USE_DISTANCE_BASED_RPM` | RPM source |
| --- | --- | --- |
| false | false | Existing fixed close/far RPMs |
| false | true | Existing TeleOp regression |
| true | either | Shared shot map; if empty/unavailable, use regression when enabled, otherwise fixed RPM |

`USE_FIRST_SHOT_LOW_RPM_OVERRIDE` still overrides the first volley's **RPM** in close autos, including map mode. Set it to **false** to use the map RPM for that first volley too. Mapped feed powers still apply when the RPM override is enabled. RPM and feed powers are held through each autonomous volley, including early path departure; subsequent volleys use the current pose/table. No new readiness gate or delay is added.

For an autonomous calibration location, add its robot X to `AIM_POINTS` and its **nominal goal distance** to `SHOTS`. This map is keyed by X and distance, not an exact X/Y pose pair. Exact inputs select exact rows; small differences in measured odometry still interpolate between nearby rows. Outside the calibrated range, endpoint hold behaves as in TeleOp. Telemetry reports the RPM source, live distance brackets, mapped RPM and feed powers; logs capture the shared configuration and actual per-volley feed requests. Invalid selected calibration fails validation during Init.

## Tune a stationary sample

1. Select Pickles 2026 Minimal Teleop with a trustworthy starting pose/localization. During Init, the tuning page labels its displayed pose as the configured starting pose; live robot pose is available after Play.
2. In Panels, set `ShotTable.TUNING_MODE = true`. This automatically selects the focused telemetry page and uses the five `TUNING_*` values: `TARGET_X`, `FLYWHEEL_RPM`, `INTAKE_POWER`, `TRANSFER_POWER`, `FEEDER_POWER` (each prefixed `TUNING_`). Normal driver controls and feed permission remain active.
3. Stop at a known shot location. Adjust `TUNING_TARGET_X` and `TUNING_FLYWHEEL_RPM` between volleys until aim and trajectory are repeatable. In manual tuning, GP2 RPM trim and moving-RPM compensation are ignored so the requested flywheel target is the number entered. The page reports the effective trim/motion as zero. Turret prediction settings are independent; use a stationary robot for these samples.
4. Adjust shooting feed values one at a time, in `[0,1]`. These are the existing `setPower` fractions while intake motors remain in `RUN_USING_ENCODER`, not explicit motor RPM values or measured electrical duty. For example `0.50` requests 50% on this API. Slower feed may improve flywheel recovery/spacing, but the result must be observed; it can also leave balls after the existing feed timer. `ShotSequenceController2026.FEED_SECONDS` remains separately adjustable and is not mapped.
5. Record robot X, nominal distance, target X, RPM, all three feed values, initial load, and the observed made/short/long/left/right/remaining-ball result. Shoot repeated full-load volleys at representative loaded battery voltages. The software count is not a verified load/score.
6. Copy successful values into the two arrays in source, in strictly increasing robot-X/distance order. Rebuild/deploy normally when ready. Panels changes do not automatically save Java calibration rows or persist after restart.

Construct aim rows with `new AimPoint(robotX, targetX)` and distance rows with `new Shot(distanceInches, flywheelRpm, intakePower, transferPower, feederPower)`. Use measured numbers; the arrays now contain the team-selected captures from 2026-12-03. Duplicate/descending inputs, null rows, nonfinite values, nonpositive RPM and out-of-range feed powers fail selected configuration validation at Init. Lookups also validate edits during a run.

Tune several distances while holding the aim geometry consistent, then verify several X positions at representative distances. If the best Target X also changes strongly with distance at the same robot X, this separable model will need another input; do not hide that effect in feeder tuning. Calibrate stationary behavior before tuning motion compensation.

## Verify the maps

Set `TUNING_MODE = false`, `ShotTable.ENABLED = true`. Optional `Pickles2026Teleop.SHOT_TUNING_TELEMETRY_ONLY = true` keeps the compact page while using the automatic maps. GP2 RPM trim works normally outside manual tuning. The distance map replaces the regression for RPM and all three shooting feed requests; the X map replaces the abrupt Shoot X/Shoot After X choice when rows exist.

Feeding settings are captured when the volley is requested, before gate preparation. Driving to another distance, changing table rows, or editing a tuning feed value cannot change those three settings halfway through that volley. The next volley captures new settings. RPM and aiming remain continuously calculated so motion compensation can operate. Normal collection continues to use its independent intake/transfer/feeder RPM values. Reverse, X cancellation, capacity behavior and approved held-RT behavior remain active.

For mapped RPM, the existing velocity-lookahead correction evaluates the distance table at predicted nominal distance and subtracts current mapped RPM, bounded by the existing compensation limit. It does not multiply distance change by an unrelated regression slope. Manual tuning suppresses that RPM correction. This is still distance lookahead, not a complete projectile flight model.

The compact page shows source, robot pose, distance/aim, target/measured flywheel RPM, effective trim/motion, the next or captured volley feed settings, interpolation brackets/endpoint holds, feed/gate phase, range permission, turret state/alignment, tracked inventory and battery. General controller/logging diagnostic blocks are omitted from this page, but detailed logging continues.

Each new TeleOp volley adds a `SHOT_SETTINGS` event to the normal match log with robot X/Y, nominal distance, aim X/Y, base/requested RPM and the three selected feed powers. Existing detailed logs retain actual applied commands, measured motor RPM and flywheel traces. Static `shoot_*_setting_power` columns continue to describe the subsystem defaults; mapped commands can differ. Read the event and actual command columns when analyzing a mapped volley. Neither a feed event nor a count drop confirms scoring.

## Software validation

`ShotTable2026Test` exercises interpolation/endpoints, invalid calibration, integrated TeleOp lookup, symmetric field halves, independent aim/distance, map-based RPM lookahead, manual tuning, captured feed through gate wait, normal collection isolation, cancellation/reverse, held RT and the default autonomous feed entry point. It uses synthetic rows and controlled mock hardware, not calibrated shots. Run it through the repository Java check runner or the Windows check script.

## Selected calibration, 2026-12-03

The initial measured maps contain 10 captures from sessions `20261203_194018_557_16dca8d4` and `20261203_194657_143_66876fd4`. Both maps retain volleys 12, 26, 17, 41, 98, 118, 135, 143, 158 and 163. Per team review, volley 41 replaces 27, 143 replaces 24, and 158 replaces 152. Source row comments identify each session and volley. Original downloaded logs are unchanged.

`ENABLED` is true and `TUNING_MODE` is false, so TeleOp selects automatic maps. Gentle predictive turret aim is enabled (see `Turret_2026_Setup.md`). Measured distances span approximately 47.02–69.95 inches; outside this range the table holds its nearest endpoint. These are operator-selected tuning requests, with no recorded score outcomes or per-ball RPM trace. The map is not required to be monotonic in RPM; RPM and aim observations are retained without fitting or averaging. Per team request, all shooting-feed rows now use intake/transfer/feeder `0.4 / 0.5 / 0.3`; their original captured feed values remain in adjacent source comments. Manual tuning feed defaults match that baseline. The shared shot sequence boost end power was reduced from `0.90` to `0.88`, then to `0.87`, with start power and timing unchanged.

## RPM trim to calibration and single-ball feeding

All 10 distance-map RPM values are now 10 RPM above their selected captures (a change to the rows, not a driver trim). Aim points and distance inputs are unchanged. Mapped TeleOp volleys starting with exactly one tracked ball use `ShotTable.SINGLE_BALL_FEEDER_POWER = 0.60`; intake and transfer remain mapped at 0.4 and 0.5. All other starting counts use the mapped feeder 0.3. Selection is captured before gate preparation and retained even when feeding clears occupancy. This does not detect the last ball of a multi-ball volley. Manual tuning, default autonomous feed and normal collection remain independent. `SHOT_SETTINGS` and tuning telemetry report the selected feed profile.

## Close-range revision

Per team selection, the six points at 47.0166–53.3138 inches have been lowered by 15 RPM from their previous values. Since all rows previously received +10 RPM, these six are now 5 RPM below their original captures; the four farther points retain +10 RPM. Normal linear interpolation transitions between the last close point and the next point at 62.4646 inches. Source comments record the previous close RPM values. Boost end power is now 0.85 (previously 0.87); start power 0.80 and timing remain unchanged.

## TeleOp target-alignment feed gate

Per team request, feeding now requires current target alignment within `Pickles2026Teleop.SHOOT_AIM_TOLERANCE_DEGREES` (8 degrees, live in Panels; previously 5). Tracking mode uses measured turret angle versus the current predictive/calibrated target, and rejects unreachable targets or unknown angle. Chassis/fixed modes use normalized chassis heading error including shooter offset. This is separate from tighter LED alignment/settling criteria and imposes no extra speed/hold-time requirement. Invalid tolerance fails Init and blocks live feeding.

Aim loss cancels feed and boost, leaving flywheel spin ownership unchanged. Holding RT can start a new volley when alignment returns, consistent with existing permission-filtered trigger behavior. Telemetry Shooting aim gate reports ALLOWED/BLOCKED and error/limit. This affects TeleOp only; verify physical calibration and feeding behavior on the robot.

## Allowed shooting distance

TeleOp feed permission allows nominal goal distances from 30 to 80 inches (inclusive), per team selection. This does not extend measured calibration: below/above the shot-map domain, lookup holds the nearest measured endpoint. Aim alignment and other existing permissions still apply.

Latest boost adjustment: shared BOOST_END_POWER is 0.82 (previously 0.85), per team request. Start power remains 0.80 and timing is unchanged.

## Three additional captures

Added the three captures from Downloads `samples (3).csv`, matching `ShotTableRows (4).txt`. The other four loose download files duplicate the earlier sessions and were not imported again. Both maps now have 13 sorted rows. Existing hand-edited RPM and aim values were preserved; no prior +10/-15 RPM adjustments were applied to these new measurements.

| Volley | Robot X (in) | Goal distance (in) | Target X (in) | RPM | Intake / transfer / feeder |
| --- | ---: | ---: | ---: | ---: | --- |
| 7 | 92.1905 | 54.7844 | 54 | 3100 | 0.4 / 0.5 / 0.3 |
| 13 | 103.1212 | 61.0860 | 52 | 3125 | 0.4 / 0.5 / 0.3 |
| 35 | 98.7497 | 64.4052 | 38 | 3270 | 0.4 / 0.5 / 0.3 |

The team explicitly confirmed volley 35 Target X = 38. These points change interpolation in the surrounding X/distance intervals; they are captured settings, not automatic score confirmations. TUNING_MODE remains true for continued tuning; set it false to use the automatic map.

## Team adjustments after interpolation review

Volleys remain identifiable by their original captures, but two requested values now differ from those observations: volley 35 at robot X 98.74968280942421 uses Target X 50 (captured as 38), and the distance row 66.08187408182586 uses 3300 RPM (previous working value 3100). These are team-selected tuning adjustments, not additional measured captures. Neighboring RPM rows at 66.9228 and 69.9525 inches remain 3110 and 3185; interpolation therefore still decreases after 66.0819. TUNING_MODE remains true until disabled for automatic-map testing.

## Latest map selection

Reverted the 66.08187408182586-inch row to 3100 RPM and temporarily excluded the 64.40518410302032-inch, 3270-RPM row (retained as a source comment). The independent aim row at robot X 98.74968280942421 still uses Target X 50. There are now 12 active distance rows and 13 aim rows; tuning mode remains on.

## Held-trigger reach assist

In tracking mode, either RT requests chassis assistance as well as shooting. The robot turns only enough to bring the mapped target bearing into turret travel with a 5-degree interior margin; it does not move forward/back to change goal distance. Bumpers GP1 LB / GP2 RB can pre-aim without feeding. Once the turret reaches the mapped/predicted target within the existing 8-degree gate and the robot is within 30–80 inches, held RT can start feeding. Translation stays manual; rotation returns to the driver when requests are released. See Turret_2026_Setup.md.

## Continuous TeleOp flywheel

The flywheel starts at Play and receives the selected compensated RPM on every active TeleOp update. GP1 RB no longer toggles it off; the AUTO_AIM_STARTS_SHOOTER option has been removed. Aim/range gates, X and reverse govern feeding without stopping flywheel spin. Init and Stop still explicitly stop the flywheel. Autonomous and standalone tests retain their own shooter ownership.

## Switchable four-pass cutoff

`ShotSequenceController2026.USE_SHOT_PASS_LIMIT = true` is the current default. In Panels > Configurables > ShotSequenceController2026, set it false and Save to restore timed-only feeding for the next volley. A live mode edit does not change an active volley. The shared controller applies to TeleOp, autonomous and test modes that use it.

Count mode ends feeding on four qualified shooter/top-beam blocked-to-clear cycles or FEED_SECONDS, whichever happens first. The timer is still the maximum feed duration; gate-preparation time does not count. Debounce starts at SHOT_PASS_MIN_BLOCKED_SECONDS = 0.010 and SHOT_PASS_MIN_CLEAR_SECONDS = 0.010, both tunable and captured per volley. Only feed-phase fresh samples count. Continuous blockage, repeated samples and unqualified pulses do not create passes; absent passes fall back to time. Existing occupancy count is independent and still clears at feed start.

On the fourth qualified pass, the intake update requests the closed gate position and zero velocity on all three feed motors immediately. The next shot-controller update records SHOT_PASS_LIMIT_COMPLETE and clears boost/feed; flywheel spin ownership remains unchanged. Autonomous normal-completion callbacks and tuning capture recognize both counted and timed completion. Autonomous departure delays remain measured from feed start. Held-trigger permission behavior is unchanged. Normal collection can resume behind the closed gate after the sequence ends.

Telemetry Feed cutoff / passes / end reports the selected volley mode, pass count and completion reason; existing shot-phase logs retain the reason. Verify the physical beam clears between balls, distinguishes holes/noise, and the gate closes in time. Passes are sensor observations, not verified launches or scores; a fifth ball already past the gate cannot be intercepted. Set the boolean false if sensing is unreliable. Desktop ShotPassLimit2026Test covers noise, fresh samples, immediate physical output requests, four-pass completion, five passes in timed mode, timer fallback, gate preparation, cancellation, per-volley mode snapshots, autonomous callback and tuning-capture acceptance.

## Solo turret second-shot aim adjustment

Added robot-X aim row `new AimPoint(35.0, 59.0)` for the solo turret autonomous second shooting stop around (35,120). Previous interpolation returned Target X 61 there. Neighboring existing rows at robot X 31.3140 and 43.1550 retain Target X 61, so interpolation changes only between those brackets. This shared aim row also affects TeleOp and other autonomous shots in that X interval. RPM and feed rows are unchanged.

Solo turret second-shot RPM adjustment: at planned pose (35,120), nominal goal distance is hypot(60-35,84-120) = 43.82921400162225 inches. Added that distance at 2945 RPM (+50 from the old nearest-endpoint hold of 2895). Existing RPM rows and feed powers are unchanged. Shared table now holds 2945 below this new low endpoint and interpolates back toward 2895 at 47.0166 inches. Preload distance (~51.58 inches) lies outside the changed interval.

## First and final solo turret volleys +33 RPM

Added exact-distance rows for the planned first pose (54.178,8.75) and final pose (42.924,14.3419), each 33 RPM above its pre-edit map interpolation. Both values were computed from the same pre-edit table so neither adjustment includes the other. Existing rows, feed powers, aim targets and the second-shot 2945-RPM point remain unchanged. Shared TeleOp/autonomous interpolation changes around each new distance row.

first: distance 51.579630 inches, RPM 2908.789 -> 2941.789
last: distance 48.746814 inches, RPM 2900.373 -> 2933.373

## TeleOp practice review, session 20261204_182355_304

Matched the user's corrected notes to actual TeleOp sequence IDs in Downloads match (1).csv and shot_detail (2).csv. RPM adjustments affect base map RPM at recorded request distance, excluding driver/motion compensation. Aim corrections use the explicit new Target X supplied by the user, regardless of perspective words left/right. Original rows remain. Added preservation anchors only where needed to keep the pre-edit values at user-reported perfect shots 4,5,6,7,9,11,12,17,18,19; shot 6 was a cancelled request in the log, so the annotation is user-reported, not a verified launch.

| Map | TeleOp ID | Old lookup | New lookup |
| --- | ---: | ---: | ---: |
| AimPoint | 8 | 61.000 | 59.500 |
| AimPoint | 10 | 54.898 | 51.000 |
| AimPoint | 16 | 59.250 | 53.000 |
| AimPoint | 20 | 61.000 | 59.000 |
| Shot | 2 | 3027.057 | 3060.057 |
| Shot | 8 | 0 (held for retest) | 2916.869 | 2916.869 |
| Shot | 13 | 3179.784 | 3164.784 |
| Shot | 14 | 3200.000 | 3180.000 |
| Shot | 15 | 0 (held for retest) | 2915.868 | 2915.868 |
| Shot | 21 | 3129.623 | 3079.623 |

Shared maps remain separable: distance selects RPM, robot X selects Target X. New points and anchors can create steep interpolation segments; they apply in both field halves and all map-using autonomous modes. They are user-requested candidates, not measured successful recalibrations. Original downloaded logs are unchanged.

## Latest practice review: session 20261204_192202_832

Source: latest download shot_detail (3).csv, TeleOp session 185996c6, 54 IDs. Used actual log sequence IDs. The latest 43-item note list supersedes earlier partial notes. Ignored shot 1 at the user's correction; 18/43 and unreviewed 44–54 are not retuned. Right = +1.5 field inches Target X; left, including slightly, = -1.5. Base RPM excludes logged moving compensation; configured trim was zero. Verified pre-edit map matches logged pre-compensation RPM and Target X for all corrected requests.

| Map | ID | Delta | Previous | New |
| --- | --- | ---: | ---: | ---: |
| AimPoint | 6 | 0 (held for retest) | 55.009 | 55.009 |
| AimPoint | 11 | +1.5 | 59.799 | 61.299 |
| AimPoint | 14 | -1.5 | 55.946 | 54.446 |
| AimPoint | 22 | 0 (held for retest) | 54.925 | 54.925 |
| AimPoint | 23 | -1.5 | 61.000 | 59.500 |
| AimPoint | 24 | -1.5 | 58.310 | 56.810 |
| AimPoint | 29 | -1.5 | 61.000 | 59.500 |
| AimPoint | 38 | -1.5 | 59.555 | 58.055 |
| Shot | 7 | -40 | 3136.310 | 3096.310 |
| Shot | 8 | 0 (held for retest) | 2916.869 | 2916.869 |
| Shot | 15 | 0 (held for retest) | 2915.868 | 2915.868 |
| Shot | 24 | -33 | 2907.354 | 2874.354 |
| Shot | 26 | +40 | 3102.233 | 3142.233 |
| Shot | 27 | +25 | 3124.498 | 3149.498 |
| Shot | 29 | +25 | 3101.899 | 3126.899 |
| Shot | 30 | -50 | 3066.195 | 3016.195 |
| Shot | 37 | +25 | 2932.602 | 2957.602 |
| Shot | 42 | +33 | 2954.386 | 2987.386 |
| Shot | auton first | -20 | 2941.789 | 2921.789 |

Preservation anchors retain pre-edit map values at unadjusted logged request positions/distances, including perfect/ignored/unreviewed entries. They do not guarantee the same moving compensation at neighboring predicted distances. Existing source values remain except the explicitly retuned autonomous preload row (-20 RPM). The shared map is increasingly dense, with potentially sharp segments; these are requested tuning candidates and require retesting. Source comments preserve session/ID and prior values.

Review decision: hold RPM changes for TeleOp IDs 8 and 15, and aim changes for IDs 6 and 22, at their old values pending retest. Their distance/X inputs are nearly identical but requested corrections conflict. All other explicit corrections, including autonomous preload -20 RPM, are applied.

Latest preload correction supersedes the earlier -20 request: add 40 RPM to the current 2921.7892006054585, giving 2961.7892006054585 at nominal distance 51.57962954500546. TeleOp changes and four held conflicting points remain as reviewed. This is a shared distance-map row, so nearby TeleOp distances also interpolate toward the new value.

## Newest review: 20261204_195002_362 (a935101f)

Source Downloads shot_detail (4).csv, 21 TeleOp sequence IDs. Applied notes to IDs 1–18 only. Latest accepted observations become explicit rows in both maps; perfect means unchanged logged base lookup, not a software-inferred score. No motion compensation is baked into RPM. Previous table matched logged values before editing.

Nearby replacement policy: 0.5 inches in the relevant input (robot X for aim, nominal distance for RPM); remove old rows differing by more than 0.05 target-X inches or 1 RPM from their nearest latest point. Exact duplicate inputs are replaced. Only older rows are removed; all latest 18 accepted/requested values are retained. Shared autonomous rows are subject to this policy too.

| Map | ID | Delta | Old | New |
| --- | ---: | ---: | ---: | ---: |
| AimPoint | 13 | -2 | 54.585 | 52.585 |
| AimPoint | 14 | -2 | 60.123 | 58.123 |
| AimPoint | 15 | -2 | 61.000 | 59.000 |
| AimPoint | 16 | -2 | 61.000 | 59.000 |
| Shot | 9 | +15 | 2947.151 | 2962.151 |
| Shot | 17 | +25 | 2897.871 | 2922.871 |
| Shot | 18 | +25 | 2940.483 | 2965.483 |

Removed conflicting/duplicate older rows (retained here for reference):

- AimPoint (25.302470049520178, 61.0); nearest new input gap 0.3667 inches.
- AimPoint (49.22470453217274, 61.0); nearest new input gap 0.0995 inches.
- AimPoint (76.50313730314961, 56.13367597780707); nearest new input gap 0.3852 inches.
- AimPoint (76.92267470472441, 54.4463545099978); nearest new input gap 0.0344 inches.
- AimPoint (103.12115526574803, 52.0); nearest new input gap 0.0271 inches.
- Shot (43.82921400162225, 2945.0, 0.4, 0.5, 0.3); nearest new input gap 0.2879 inches.
- Shot (47.01658474148242, 2895.0, 0.4, 0.5, 0.3); nearest new input gap 0.1830 inches.
- Shot (50.23695569672142, 2905.0, 0.4, 0.5, 0.3); nearest new input gap 0.2100 inches.
- Shot (50.32286124639327, 2874.3538080406042, 0.4, 0.5, 0.3); nearest new input gap 0.2959 inches.
- Shot (50.44834045552058, 2910.791932498229, 0.4, 0.5, 0.3); nearest new input gap 0.2053 inches.
- Shot (50.57161835785014, 2914.1697412526178, 0.4, 0.5, 0.3); nearest new input gap 0.0820 inches.
- Shot (50.80118496475638, 2920.4598555380653, 0.4, 0.5, 0.3); nearest new input gap 0.1476 inches.
- Shot (51.2443386123866, 2957.6022447434143, 0.4, 0.5, 0.3); nearest new input gap 0.0674 inches.
- Shot (51.421962657817836, 2937.4691352753734, 0.4, 0.5, 0.3); nearest new input gap 0.1102 inches.
- Shot (51.57962954500546, 2961.7892006054585, 0.4, 0.5, 0.3); nearest new input gap 0.2679 inches.
- Shot (52.5671627984864, 2933.0, 0.4, 0.5, 0.3); nearest new input gap 0.3765 inches.
- Shot (52.662750875155886, 2935.0, 0.4, 0.5, 0.3); nearest new input gap 0.2809 inches.
- Shot (53.31377504245257, 2950.0, 0.4, 0.5, 0.3); nearest new input gap 0.0805 inches.
- Shot (53.354832525725186, 2987.3861196839343, 0.4, 0.5, 0.3); nearest new input gap 0.0394 inches.
- Shot (54.34399779341436, 3060.0574104074294, 0.4, 0.5, 0.3); nearest new input gap 0.2536 inches.
- Shot (55.385035089823276, 3016.1952432768953, 0.4, 0.5, 0.3); nearest new input gap 0.3454 inches.
- Shot (55.62412000009046, 3068.66138564863, 0.4, 0.5, 0.3); nearest new input gap 0.1063 inches.
- Shot (57.35127077357336, 3086.4768123943036, 0.4, 0.5, 0.3); nearest new input gap 0.4911 inches.
- Shot (64.53539879755569, 3125.6706248691935, 0.4, 0.5, 0.3); nearest new input gap 0.2353 inches.
- Shot (65.21168902383549, 3096.3101215231763, 0.4, 0.5, 0.3); nearest new input gap 0.4410 inches.

Latest autonomous-specific request supersedes nearby-row cleanup at the preload distance: restore 51.57962954500546 at 2986.7892006054585 RPM, +25 from its last explicit 2961.7892006054585 setting. This preserves explicit autonomous tuning rather than deriving a new baseline after removal. Latest TeleOp accepted points remain exact; shared interpolation around the preload distance changes.

Latest clarification: autonomous preload is now fixed directly in CloseShootingAloneWithTurret.SHOOTER_FLYWHEEL_RPM_Low at 2986.7892006054585, with USE_FIRST_SHOT_LOW_RPM_OVERRIDE true. This preserves the requested +25 from last explicit 2961.7892006054585 through startup and the first volley, independent of live map/distance. Removed the dedicated preload row just restored during this review, so TeleOp retains the newest reviewed map. finishFirstVolley releases the override; later volleys continue their current selection. Fixed preload must be finite/positive at Init.

## Aim-only review, 20261204_202301_677 (88e17652)

Newest download shot_detail (5).csv has 21 TeleOp IDs; user notes cover 1–11 only. Targets match pre-edit lookup before applying deltas. IDs 5/6/10/11 get +1.5 Target X, ID 9 gets -0.5. Latest perfect IDs 1/2/3/4/7/8 remain exact. Nearby older conflicts replaced under the existing 0.5-inch input / 0.05-inch output mismatch rule. RPM/feed array is byte-for-byte unchanged; autonomous fixed preload is untouched.

| ID | Old Target X | New Target X |
| --- | ---: | ---: |
| 5 | 53.785 | 55.285 |
| 6 | 50.421 | 51.921 |
| 9 | 60.899 | 60.399 |
| 10 | 60.699 | 62.199 |
| 11 | 52.106 | 53.606 |

Removed older aim rows: [(9.652890182855561, 61.0), (21.03722760057825, 61.0), (32.85899004598303, 60.161701450775716), (78.85032834030511, 55.085666268402555), (92.19052772822343, 54.0)].

## Confirmed 23-fed-volley review (20261204_204636_694)

Source shot_detail (9).csv, session eb948f7e. The log has 26 sequence starts; IDs 7/8/22 have no feed-phase samples. User confirmed that notes 1–23 refer to the remaining 23 fed volleys in order. A cancelled sequence that reached feeding remains in the list (log ID 24). Feed observations do not prove ball launches or scoring. Mode remains automatic; fixed autonomous preload is unchanged.

Observation -> log ID: 1->1, 2->2, 3->3, 4->4, 5->5, 6->6, 7->9, 8->10, 9->11, 10->12, 11->13, 12->14, 13->15, 14->16, 15->17, 16->18, 17->19, 18->20, 19->21, 20->23, 21->24, 22->25, 23->26.

| Map | Observation | Log ID | Delta | Previous | New |
| --- | ---: | ---: | ---: | ---: | ---: |
| AimPoint | 2 | 2 | -1 | 58.000 | 57.000 |
| AimPoint | 10 | 12 | -1 | 58.838 | 57.838 |
| AimPoint | 19 | 21 | +0.5 | 51.217 | 51.717 |
| Shot | 7 | 9 | -20 | 2921.571 | 2901.571 |
| Shot | 9 | 11 | -15 | 3200.000 | 3185.000 |
| Shot | 11 | 13 | +40 | 2926.317 | 2966.317 |
| Shot | 12 | 14 | +40 | 2930.465 | 2970.465 |
| Shot | 17 | 19 | -20 | 3120.084 | 3100.084 |
| Shot | 21 | 24 | -40 | 3146.914 | 3106.914 |

All 23 accepted/requested values are explicit in each map; perfect notes preserve recorded base/aim request values. Old rows within 0.5 inches in map input are replaced when they conflict (>0.05 Target X inches / 1 RPM); exact inputs replaced. RPM deltas exclude motion compensation/trim. New shared interpolation affects other field positions and map-using autonomous shots.

Removed older rows for reference:
- AimPoint (29.711890032910926, 59.5); input gap 0.3639 inches.
- AimPoint (31.229303314929872, 61.0); input gap 0.4253 inches.
- AimPoint (31.314010019377463, 61.0); input gap 0.3406 inches.
- AimPoint (37.40383118156373, 58.260286457582); input gap 0.3791 inches.
- AimPoint (38.06268646961122, 59.75112059790366); input gap 0.2797 inches.
- AimPoint (47.00743187130906, 58.05486261636576); input gap 0.0267 inches.
- AimPoint (47.05134354238435, 59.58348264067257); input gap 0.0172 inches.
- AimPoint (67.30569674274115, 58.83596689271201); input gap 0.0205 inches.
- AimPoint (88.00085353100395, 51.0); input gap 0.4852 inches.
- AimPoint (90.86628590981792, 53.05178176912823); input gap 0.0952 inches.
- AimPoint (103.14827986589567, 52.067291948175836); input gap 0.0820 inches.
- Shot (46.83355672268789, 2922.8711441770115, 0.4, 0.5, 0.3); input gap 0.0111 inches.
- Shot (49.65836967207833, 2916.0164585038565, 0.4, 0.5, 0.3); input gap 0.1555 inches.
- Shot (49.93551080110688, 2910.7396049028066, 0.4, 0.5, 0.3); input gap 0.1216 inches.
- Shot (50.027000965812384, 2908.9976036098947, 0.4, 0.5, 0.3); input gap 0.2131 inches.
- Shot (51.31174412968352, 2949.962047971665, 0.4, 0.5, 0.3); input gap 0.2201 inches.
- Shot (52.00866692038937, 2910.0, 0.4, 0.5, 0.3); input gap 0.2689 inches.
- Shot (52.94362347464813, 2941.4714786393847, 0.4, 0.5, 0.3); input gap 0.4036 inches.
- Shot (54.09034995988656, 3041.4225916832083, 0.4, 0.5, 0.3); input gap 0.1871 inches.
- Shot (54.78442532782565, 3060.0, 0.4, 0.5, 0.3); input gap 0.2576 inches.
- Shot (54.85260277049414, 3060.7032450520337, 0.4, 0.5, 0.3); input gap 0.3258 inches.
- Shot (56.86017632544242, 3081.4112111160543, 0.4, 0.5, 0.3); input gap 0.4194 inches.
- Shot (60.05663658236138, 3114.382451627825, 0.4, 0.5, 0.3); input gap 0.2856 inches.
- Shot (64.77068599398096, 3115.4558527943104, 0.4, 0.5, 0.3); input gap 0.1757 inches.
- Shot (66.08187408182586, 3150.0, 0.4, 0.5, 0.3); input gap 0.1171 inches.
- Shot (66.92281448381658, 3150.0, 0.4, 0.5, 0.3); input gap 0.1253 inches.
- Shot (71.21302270969501, 3167.0, 0.4, 0.5, 0.3); input gap 0.3854 inches.
- Shot (71.36255373154646, 3180.0, 0.4, 0.5, 0.3); input gap 0.2358 inches.

## Latest 17 observations: 20261204_212526_024 / c983bd35

Source shot_detail (10).csv: 22 starts, 20 fed volleys. Retain confirmed fed-volley numbering: exclude no-feed IDs 16 and 21. Notes 1–15 -> IDs 1–15, note 16 -> ID 17, note 17 -> ID 18. Remaining fed IDs 19/20/22 have no notes and are not deliberately retuned; interpolation may still affect them. Observed fed cancellations (IDs 13/15) stay in the list. Latest perfect/no-adjustment values are explicit rows. Shot 3 +33 RPM is a requested candidate (user said “I think”). RPM changes exclude motion compensation.

| Map | Note | Log ID | Delta | Old | New |
| --- | ---: | ---: | ---: | ---: | ---: |
| AimPoint | 1 | 1 | +1 | 61.000 | 62.000 |
| AimPoint | 6 | 6 | -0.5 | 60.925 | 60.425 |
| AimPoint | 9 | 9 | +1 | 60.637 | 61.637 |
| AimPoint | 11 | 11 | +0.25 | 54.219 | 54.469 |
| AimPoint | 16 | 17 | +1 | 59.087 | 60.087 |
| AimPoint | 17 | 18 | -0.25 | 61.000 | 60.750 |
| Shot | 3 | 3 | +33 | 2927.861 | 2960.861 |
| Shot | 4 | 4 | +33 | 2954.421 | 2987.421 |
| Shot | 10 | 10 | +33 | 3199.361 | 3232.361 |
| Shot | 12 | 12 | +33 | 3048.577 | 3081.577 |
| Shot | 13 | 13 | +33 | 2955.731 | 2988.731 |
| Shot | 14 | 14 | +25 | 2926.912 | 2951.912 |
| Shot | 16 | 17 | -50 | 3082.553 | 3032.553 |

Removed nearby older conflicts with the established 0.5-inch input radius and output mismatch thresholds (0.05 aim inches / 1 RPM). No latest rows are removed. Fixed autonomous preload is independent and unchanged. All shared-map interpolation changes require retesting. Removed rows:
- AimPoint (9.508730670598549, 60.39933406754074); input gap 0.3642 inches.
- AimPoint (17.315748319851135, 61.0); input gap 0.0724 inches.
- AimPoint (18.770818034494955, 59.5); input gap 0.3098 inches.
- AimPoint (35.0, 59.0); input gap 0.1599 inches.
- AimPoint (71.20336337352363, 58.5); input gap 0.1618 inches.
- AimPoint (71.62833146222933, 56.810253756042634); input gap 0.2632 inches.
- AimPoint (81.9534806379183, 53.7001234275434); input gap 0.3365 inches.
- Shot (44.11713660697518, 2965.48338381613, 0.4, 0.5, 0.3); input gap 0.3813 inches.
- Shot (44.77242116623325, 2948.722266922521, 0.4, 0.5, 0.3); input gap 0.2740 inches.
- Shot (44.935181073006746, 2944.5591323201857, 0.4, 0.5, 0.3); input gap 0.4368 inches.
- Shot (44.94814300469619, 2944.2275871171983, 0.4, 0.5, 0.3); input gap 0.4497 inches.
- Shot (46.644567195390565, 2900.835806005237, 0.4, 0.5, 0.3); input gap 0.2021 inches.
- Shot (46.82240939068753, 2901.5714148541565, 0.4, 0.5, 0.3); input gap 0.3799 inches.
- Shot (49.81388127806464, 2913.055468985879, 0.4, 0.5, 0.3); input gap 0.0604 inches.
- Shot (50.63359298210833, 2915.8678430568616, 0.4, 0.5, 0.3); input gap 0.4499 inches.
- Shot (50.65361940421422, 2916.416566085321, 0.4, 0.5, 0.3); input gap 0.4699 inches.
- Shot (50.67014133555156, 2916.869266230733, 0.4, 0.5, 0.3); input gap 0.4865 inches.
- Shot (51.73976813359976, 2925.41884748284, 0.4, 0.5, 0.3); input gap 0.4846 inches.
- Shot (52.53999439986865, 2927.88496090517, 0.4, 0.5, 0.3); input gap 0.0076 inches.
- Shot (53.190112231460354, 2962.1507322491793, 0.4, 0.5, 0.3); input gap 0.1466 inches.
- Shot (53.39425531567234, 2990.2824051914854, 0.4, 0.5, 0.3); input gap 0.3508 inches.
- Shot (54.277434094337885, 3046.4300282179693, 0.4, 0.5, 0.3); input gap 0.0802 inches.
- Shot (54.52684656444577, 3053.105725859065, 0.4, 0.5, 0.3); input gap 0.1692 inches.
- Shot (56.25037207704996, 3075.1211274225916, 0.4, 0.5, 0.3); input gap 0.4677 inches.
- Shot (56.278875611096524, 3075.415139173387, 0.4, 0.5, 0.3); input gap 0.4962 inches.
- Shot (59.21560883871568, 3105.707315450927, 0.4, 0.5, 0.3); input gap 0.2262 inches.
- Shot (59.77100022623326, 3111.4361346897617, 0.4, 0.5, 0.3); input gap 0.3292 inches.
- Shot (60.91454412033962, 3123.2317015787085, 0.4, 0.5, 0.3); input gap 0.1446 inches.
- Shot (61.037339879564044, 3149.498330344841, 0.4, 0.5, 0.3); input gap 0.0218 inches.
- Shot (61.08597520810877, 3125.0, 0.4, 0.5, 0.3); input gap 0.0268 inches.
- Shot (64.94635336713156, 3100.0839299203963, 0.4, 0.5, 0.3); input gap 0.1883 inches.
- Shot (73.58497690274633, 3200.0, 0.4, 0.5, 0.3); input gap 0.0710 inches.

## Timed feeding rollback and turret-snap review

USE_SHOT_PASS_LIMIT now defaults false at user request, restoring FEED_SECONDS timed feeding; optional count implementation remains available. Both normal-map and count-mode regression checks pass (116 and 34 checks).

Reviewed downloaded sessions in shot_detail (3)/(4)/(5)/(9)/(10).csv. These particular files contain match-style SAMPLE/event rows despite their filenames, with angle targets/measured angles but not individual servo-command traces. Ready turret samples stayed READY; no 180-degree target flip was found around active shots. Several fast target changes correlate with reported chassis heading and/or pose-dependent aim-map changes. Example: (9), log sequence 19, 84.933 s, at feed start: target +3.33 degrees, heading -2.06 degrees, aim X +0.68 inches, target/measured error 5.81 degrees. In (10), sequence 16 at 114.147 s (cancelled, not feeding), target changed +9.81 degrees over 0.102 s with heading -15.09 degrees, pose movement 3.06 inches and aim X shifting 57.13 to 53.71. These are correlations, not verified physical snap causes. Current firing gate allows up to 8-degree error without a separate settling/yaw-rate hold.

Count-based endings in these sessions occurred around 0.62–0.65 seconds of feed (last active sample), shorter than the one-second fallback. That establishes early cutoff, not ball count accuracy or its effect on scores. No turret fault transition directly links cutoff to a snap. Suggested follow-up, not implemented: smoother/less sensitive aim-map calibration, target-X/Y snapshot per volley while retaining robot-pose compensation, and measured readiness/settling review.

## TeleOp low-motion feeding gate

Latest user request changes SHOOT_AIM_TOLERANCE_DEGREES from 8 to 6. Feed permission additionally requires measured chassis translation <= MAX_SHOOT_TRANSLATION_IPS (3 in/s) and absolute yaw rate <= MAX_SHOOT_ROTATION_DEGREES_PER_SECOND (10 deg/s), continuously for SHOOT_MOTION_SETTLE_SECONDS (0.10 seconds). These are live Panels fields on Pickles2026Teleop. Driver movement control remains manual; the gate controls feeding, not drivetrain commands.

Exceeding either limit during a volley cancels feed/boost; a held RT can start a new volley after low motion settles and aim/range/startup permission returns. Invalid measurements/limits block feed, invalid configuration fails Init, and the settle timer resets on Init/Play. Flywheel stays enabled. Timed feeding remains selected (USE_SHOT_PASS_LIMIT=false). Autonomous behavior is unchanged. Telemetry Shooting motion gate reports permission, measured speed/yaw and limits.

Observed feeding samples in recent (10)/(9) downloads reached 34.3/42.03 in/s and 70.02/99.13 deg/s; medians were approximately 0.08 in/s and 0.55/0.57 deg/s. The limits are conservative starting settings, not a validated moving-shot envelope or scoring guarantee. Hardware-test slow creep, turning, RT reach assist, stop/settle and held-trigger recovery. Desktop checks cover diagonal magnitude, threshold boundaries, settle/restart, invalid values and feed cancellation/recovery.

## TeleOp collection pause before shooting permission

Held RT now sets waitingForShotPermission while aim, motion, range or startup permission is blocked. Intake, transfer and feeder stop and the gate stays closed. The selected collection mode is preserved: releasing RT resumes prior collection, while a selected stop remains stopped. Jam reverse retains priority. Once permission returns, existing gate preparation and feeding take over; flywheel continues running throughout. Autonomous is unchanged.

Validation: compilation succeeded; ShotTable2026Test passed 145 checks, IntakeLedFeedback2026Test 16 and ShotPassLimit2026Test 34. IntakeCounting2026Test reaches an existing stale assertion expecting intake shooting power 0.5; the current production default is 0.4, independent of this pause. Hardware verification is still needed.
