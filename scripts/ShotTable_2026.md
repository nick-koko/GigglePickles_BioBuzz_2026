> Current TeleOp RPM edits: use ShotTable.UPPER_RPM_POINTS or LOWER_RPM_POINTS. See SideRpmCurves_20261207.md. SHOTS remains shared feed/legacy-autonomous calibration.

# Shared shot table and TeleOp tuning

## Current tuning workflow (December 7, 2026)

Tuning is currently OFF in Pickles2026Teleop after the successful December7 imports. To enter the workflow below, set ShotTable.TUNING_MODE=true. In Panels open **ShotTable**. Keep `TUNING_FOLLOW_CALCULATED=true`.

1. Move to the test position. Until edited, `TUNING_FLYWHEEL_RPM`, `TUNING_TARGET_X`, `TUNING_TARGET_Y`, and the three `TUNING_*_POWER` fields follow the calculated TeleOp settings. X/Y include the current picture blend and regional corrections; RPM includes the distance bonus and driver trim. The single-ball feeder selection is included. Moving-RPM compensation stays disabled in calibration mode.
2. Edit any of those fields and Save in Panels. Each edited field becomes an absolute override; unedited fields continue following automatically. The compact telemetry lists pinned fields. These are final targets: no extra picture/region correction or RPM bonus is added to an edited value.
3. Shoot a stationary tuning volley and wait for feeding to finish. Automatic tuning inputs hold during the volley. An explicit aim/RPM edit during the volley invalidates that candidate; shoot again before keeping it.
4. Increment `CAPTURE_REQUEST_ID` (1,2,3...) and Save, or press GP2 Y. A successfully accepted capture saves the last completed volley and **releases all overrides**. The next loop follows the live map at the current pose. A rejected, duplicate, unfinished, or cancelled capture keeps your edits.
5. To discard edits without saving, increment `TUNING_RESET_REQUEST_ID` and Save. Init also resets pins. Disabling/re-enabling tuning restarts automatic following. For the old all-manual mode, explicitly choose `TUNING_FOLLOW_CALCULATED=false`.

Accepted captures are queued for background export on the Control Hub under `FIRST/shot_tuning2026/<session>/samples.csv`, plus `ShotTableRows.txt`. Check **Points kept / exported**, export status and path before collecting the files. File-write failure is reported; acceptance alone is not proof of durable storage. Keep the session/export until retrieved. The file records pose, heading, nominal distance, final target X/Y, requested RPM, actual selected feed powers and request diagnostics. It is a tested request, not an automatically verified score.

Per the selected workflow, capture does **not** alter the active map or laptop source. Send samples.csv for review/import and redeploy approved changes. Do not paste final RPM/aim rows blindly: distance bonuses, picture blending and regional offsets could be applied again. The exported CSV, including Y, is the authoritative capture.

## Two independent calibration inputs

`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/shot/ShotTable.java` holds both maps:

| Map | Input | Outputs |
| --- | --- | --- |
| `AIM_POINTS` | Robot field X, inches | Target field X, inches |
| `SHOTS` | Existing nominal goal distance, inches | Flywheel RPM, shooting intake/transfer/feeder power fractions |

Both field halves use the same rows. TeleOp still selects the appropriate near/far target Y. Distance retains the existing physical reference (`FLOWER_CENTER_X` and `RPM_REFERENCE_Y_BELOW/ABOVE`) so tuning aim X never changes RPM distance. Confirm symmetric performance on both halves rather than assuming it from the math. A robot at the same X but a different Y can use the same aim X and a different distance/RPM/feed profile.

Between rows, values interpolate linearly. Outside the measured rows, each map holds its nearest endpoint and reports that in the focused telemetry; it does not extrapolate. Existing shooting-range limits still determine feed permission independently. A single row holds one constant setting; use at least two measured rows for a varying map.

`ShotTable.ENABLED` controls TeleOp; `TUNING_MODE` is currently false for normal practice. See the selected-calibration section below for provenance and exclusions. Disabled or empty maps retain the existing TeleOp regression/aim/feed behavior; one map can be populated before the other. The older optional `ShotCalibrationTable2026` remains as a fallback for existing callers. A populated new distance map takes precedence over it. Autonomous has its own opt-in described below. Stationary experiment profiles and normal collection speeds remain independent.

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

## Looser TeleOp motion limits

User found the initial motion gate too restrictive. MAX_SHOOT_TRANSLATION_IPS is now 6.0 (was 3.0), and MAX_SHOOT_ROTATION_DEGREES_PER_SECOND is 20.0 (was 10.0). The 0.10-second settle interval and 6-degree aim tolerance remain. Adjust both motion limits live in the Pickles2026Teleop Panels configuration. These are tuning starting points; scoring while moving still requires physical verification.

## RPM update and held aim review: 20261205_002328_267 / fb6e8789

Source: Downloads shot_detail (12).csv. Thirty sequence starts, 26 fed volleys. Notes map to fed order, skipping no-feed IDs 5, 12, 18 and 19. Right means +field X; left means -field X. All candidate RPM changes are based on rpm_before_moving_compensation with logged trim zero. Logged motion settings were 8 in/s and 10 deg/s. Final source inspection also shows 8 in/s and 10 deg/s; those existing settings were preserved during this RPM/aim-tolerance task.

### Delayed shooting

Note 5 is fed ID 6; prior ID 5 started gate preparation at 49.280 s and cancelled at 49.419 s before feeding. While nearly stationary and reachable, turret error stayed around +6.2 degrees until chassis heading changed from about 92.5 to 65.5 degrees. Feed began at 52.032 s. Note 11 is fed ID 13; prior ID 12 started at 107.846 s and cancelled at 107.950 s before feeding. Error then stayed around +6.5 degrees, with near-zero speed, until heading changed from about 120.4 to 101.2 degrees; feed began at 110.006 s. Both cases support the 6-degree aim gate as the immediate blocker. Logs show heading changes but do not record stick input, so manual input is based on the driver report. Reach assistance returns the current heading when the target is already inside turret travel; it does not correct a stationary servo tracking offset. The logs do not establish the hardware/calibration cause of that offset.

### All-session Y comparison

Deduplicated the available practice files by session. Ten TeleOp sessions have 300 starts and 279 fed volleys. Files (6), (7), (8) are duplicate copies of one session; match/detail exports are complementary, not separate runs. Autonomous data was excluded because this review concerns TeleOp. Combined result notes reconstruct 165 fed observations: 148 excluding the reverted (11) batch; the other 17 are retained only for sensitivity analysis. Earlier held/ignored notes and observations with no feed were excluded. Some references are requested corrections, not measured successful settings, and RPM-only notes treat aim as accepted under the existing import convention. Shot 24 uses a provisional midpoint (+1.5) of the requested 1–2-inch range.

For the field-half comparison, folded Y is min(robotY, 144-robotY), preserving X and mirroring only Y; this assumes the existing shared-half symmetry, not a newly verified physical symmetry. Same-X comparisons show local changes with folded Y, but also inconsistent targets at similar X/Y. A whole-session holdout check compared inverse-square weighted three-neighbor aim estimates: X-only absolute target-X error averaged 0.591 inches; folded-Y scales 0.25/0.5/1/2 averaged 0.690/0.785/0.994/1.088 inches. These errors compare estimates to operator-approved/requested targets, not measured landing error or scoring. This particular simple 2D estimator does not improve cross-session consistency; it does not prove Y has no effect. Including the reverted batch did not reverse that result. No global Y formula is justified by this check.

Examples: latest note 21 at (27.013,21.074) asks for aim X 60, versus older near-X settings of 61 nearer the end wall. Note 24 at (83.082,124.394), folded Y 19.606, proposes 54.696, while older X 83.179/folded Y 12.858 used 53.153. But latest note 26 at (21.868,135.049), folded Y 8.951, asks for 62.5, while older note at X 21.335/folded Y 9.233 used 61: almost the same X/Y still differs. Y is plausible locally, not established as the sole source of repeated retuning.

### Reviewed calibration requests (RPM applied; all aim edits held)

| Note | Log ID | Robot X | Robot Y | Distance | Aim X | Aim delta | Base RPM | RPM delta |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | 1 | 31.9590 | 12.6184 | 55.0574 | 60.6500 | +0 | 3075.5524 | -33 |
| 2 | 2 | 29.6397 | 11.5741 | 57.1561 | 59.9591 | +0 | 3042.2422 | -33 |
| 3 | 3 | 89.5181 | 17.7627 | 51.5297 | 52.1103 | +1 | 2937.3078 | +25 |
| 4 | 4 | 27.9073 | 129.8662 | 55.9790 | 61.0000 | +0 | 3072.3218 | -15 |
| 5 | 6 | 66.4564 | 130.4417 | 46.8884 | 58.7971 | +0 | 2932.4008 | +0 |
| 6 | 7 | 67.3565 | 130.8681 | 47.4420 | 57.8765 | +0.5 | 2965.1741 | +0 |
| 7 | 8 | 65.6448 | 129.8229 | 46.1693 | 58.9791 | +0 | 2917.6313 | +25 |
| 8 | 9 | 103.9852 | 11.5786 | 65.4166 | 54.1436 | +0 | 3103.2375 | +0 |
| 9 | 10 | 54.3656 | 19.4484 | 40.9412 | 60.3135 | +0 | 2965.4834 | +0 |
| 10 | 11 | 106.6456 | 10.2733 | 68.1803 | 57.9277 | +0 | 3160.3016 | +30 |
| 11 | 13 | 54.2755 | 127.5733 | 43.9477 | 60.2634 | +0 | 2979.2904 | -20 |
| 12 | 14 | 62.1647 | 132.6411 | 48.6893 | 59.2791 | +0 | 2937.4014 | +0 |
| 13 | 15 | 13.6942 | 23.2406 | 59.1226 | 61.4752 | -1 | 3127.4292 | +0 |
| 14 | 16 | 25.4501 | 18.7208 | 53.8300 | 59.8638 | -1 | 3043.7747 | -30 |
| 15 | 17 | 81.2714 | 13.1249 | 51.4757 | 54.1745 | +0 | 2936.3863 | +20 |
| 16 | 20 | 31.0655 | 10.9592 | 56.9403 | 60.4587 | +0 | 3035.1159 | +0 |
| 17 | 21 | 81.4679 | 128.1259 | 49.0710 | 54.0540 | +1 | 2927.1993 | +0 |
| 18 | 22 | 35.2053 | 122.9404 | 46.1642 | 57.8954 | +0 | 2917.8466 | +25 |
| 19 | 23 | 106.3968 | 124.2356 | 61.4131 | 58.0000 | +0 | 3125.0000 | -10 |
| 20 | 24 | 49.4926 | 12.0698 | 49.0684 | 60.8632 | +0 | 2927.2497 | +0 |
| 21 | 25 | 27.0126 | 21.0738 | 51.0237 | 61.0000 | -1 | 2928.6684 | +0 |
| 22 | 26 | 38.5229 | 21.0730 | 44.4587 | 59.8640 | +0 | 2988.0502 | +25 |
| 23 | 27 | 91.8053 | 8.7367 | 60.3283 | 55.0989 | +0 | 3124.7330 | -30 |
| 24 | 28 | 83.0824 | 124.3939 | 46.5237 | 53.1961 | +1.5 | 2910.8167 | +0 |
| 25 | 29 | 15.9385 | 129.2928 | 63.1891 | 61.0114 | +1 | 3082.4558 | +0 |
| 26 | 30 | 21.8680 | 135.0491 | 63.7186 | 59.4996 | +3 | 3109.4398 | +0 |

User confirmed RPM 7/18 +25 each, optional 11 -20 / 22 +25, and note 24 aim +1.5. Only RPM updates are applied now; all aim requests, including approved note 24, are held for future position-based map work. Current AIM_POINTS remains byte-for-byte unchanged. TeleOp aim tolerance is now 8 degrees, explicitly approved to address the delayed shots; motion thresholds are 8 in/s and 10 deg/s with 0.10-second settling, preserved from the current source. This relaxes the firing gate, not the underlying measured servo offset. No turret controller, servo calibration or autonomous constants changed.

All 26 accepted base RPM settings are explicit rows; 13 have requested RPM changes and the rest preserve recorded base RPM. Older conflicting distance rows were removed using established 0.5-inch input radius / >1 RPM mismatch, exact duplicates replaced. New batch anchors are preserved independently. Shared interpolation can affect nearby shots and map-using autonomous phases; fixed autonomous preload constant unchanged. Feed powers remain 0.4/0.5/0.3 and tuning mode remains off.

Removed older RPM rows for reference:
- new Shot(44.498398127991194, 2988.7313320845587, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 13, log seq 13; user delta +33 from 2955.731332 Input gap 0.0397 inches.
- new Shot(46.4424671792368, 2906.005196840249, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 9, log seq 9; latest accepted setting Input gap 0.0813 inches.
- new Shot(47.46126542017686, 2966.31655537495, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 11, log seq 13; user delta +40 from 2926.316555 Input gap 0.0193 inches.
- new Shot(48.21703593640836, 2970.4648811988745, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 12, log seq 14; user delta +40 from 2930.464881 Input gap 0.4722 inches.
- new Shot(48.74681396368381, 2933.372763716511, 0.4, 0.5, 0.3), // Solo turret last shot (42.924,14.3419): +33 RPM from previous interpolation 2900.372763716511 Input gap 0.0575 inches.
- new Shot(48.772211794172804, 2932.8891810965497, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 18, log seq 20; latest accepted setting Input gap 0.0829 inches.
- new Shot(49.15507740706414, 2925.59930032286, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 23, log seq 26; latest accepted setting Input gap 0.0840 inches.
- new Shot(51.53180028304996, 2937.343871791226, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 13, log seq 15; latest accepted setting Input gap 0.0021 inches.
- new Shot(55.730404067988836, 3069.7576975948405, 0.4, 0.5, 0.3), // practice 20261204_195002_362 TeleOp seq 16; latest accepted setting Input gap 0.2486 inches.
- new Shot(55.78265240550488, 3070.296635158307, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 11, log seq 11; latest accepted setting Input gap 0.1963 inches.
- new Shot(56.44073424507647, 3077.08469847365, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 22, log seq 25; latest accepted setting Input gap 0.4617 inches.
- new Shot(56.97085558081179, 3032.552859081346, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 16, log seq 17; user delta -50 from 3082.552859 Input gap 0.0305 inches.
- new Shot(58.878803892333, 3142.2331984589514, 0.4, 0.5, 0.3), // practice 20261204_192202_832 TeleOp seq 26; user delta +40; previous 3102.233198 Input gap 0.2438 inches.
- new Shot(59.44180597254711, 3108.0405214047587, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 5, log seq 5; latest accepted setting Input gap 0.3192 inches.
- new Shot(61.05918418281714, 3138.4950334974656, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 7, log seq 7; latest accepted setting Input gap 0.3540 inches.
- new Shot(61.39654536032113, 3125.0, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 17, log seq 18; latest accepted setting Input gap 0.0166 inches.
- new Shot(63.133497767102895, 3079.622863603889, 0.4, 0.5, 0.3), // practice 20261204_182355_304 TeleOp seq 21; user correction, previous 3129.622864 Input gap 0.0556 inches.
- new Shot(63.814515875391514, 3114.329589408028, 0.4, 0.5, 0.3), // practice 20261204_182355_304 TeleOp seq 15; user correction, previous 3134.329589 Input gap 0.0959 inches.
- new Shot(65.13469786926927, 3101.347146462218, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 2, log seq 2; latest accepted setting Input gap 0.2819 inches.
- new Shot(67.70735938733112, 3156.4269917047814, 0.4, 0.5, 0.3), // practice 20261204_195002_362 TeleOp seq 5; latest accepted setting Input gap 0.4730 inches.

Validation: Java compilation and ShotTable2026Test passed (145 checks). Independently checked all 26 exact base-RPM anchors, strict distance ordering, feed settings and byte-for-byte unchanged AIM_POINTS. The repository skill checker still reports pre-existing unmapped files/source drift outside this change.

## Position-aware TeleOp trial enabled

PositionAimTable2026.ENABLED now defaults true. TeleOp calls the new two-coordinate aim lookup; autonomous still calls the original one-coordinate X lookup. The 84-row X map and 47-row distance/RPM/feed map remain intact. Manual tuning overrides position aim. Existing 8-degree firing tolerance, motion settings, predictive turret settings and feed sequencing are unchanged by this implementation.

The versioned scripts/position_aim_observations_2026.json ledger contains 165 reviewed fed observations, with source session/note/log ID and original X/Y. Explicitly good aim observations are distinguished from requested corrections, unspecified aim, and the reverted batch. Initial screening found 76 explicitly good observations; a stationary screen and conflict review yield 51 averaged active anchors. Shots drifting more than 2 inches during feeding, nearby targets disagreeing by more than 0.5 inches within 1 inch of position, and chained groups extending beyond that neighborhood require retest. Conflicting requested corrections can quarantine an older good anchor; they never contribute to the active average.

The runtime map folds Y as min(Y,144-Y), preserving field X and the existing shared-half convention. Confirmed residuals relative to the original X map blend locally with inverse-square/compact weights. Influence fades to zero at a 4-inch radius; there is no global extrapolation or nearest-k neighbor switching. Exact active anchors reproduce their targets. Telemetry reports POSITION AIM when covered and the nearest anchor distance/count. The enabled flag, radius and data revision are captured in TeleOp log configuration; actual aim X and source use existing log fields.

For practice, use the normal TeleOp. Panels class PositionAimTable2026 has ENABLED (false restores X-only immediately) and INFLUENCE_RADIUS_INCHES (4.0 initially). RPM/feed calibration remains in ShotTable. Latest requested aim corrections, including shots 13/21 and the approved +1.5 for shot 24, remain inactive position candidates until confirmed; they are not lost.

The generated scripts/PositionAim_2026_review.md lists every observation disposition, conflicts and active anchor provenance. Future imports update the JSON ledger with the actual review status, then run python3 scripts/build_position_aim_2026.py. Run it with --check to detect stale generated Java/audit. Do not manually edit the generated POINTS section. This is a local trial, not proof that Y is the sole cause of misses; evaluate actual shots and turret tracking before promoting candidates.

## Deliberate two-side trials prioritized

Right-side notes 1–15 map to session 20261205_010234_278 / 696a9133 (match (3).csv, true detail shot_detail (4) (1).csv). Right ID16 remains unreviewed. Left notes 1–17 map to session 20261205_010635_544 / 96758d92 (shot_detail (14).csv). User confirmed too-close notes were fired: exclude right 3/4/15 and left 13 from calibration, retaining their IDs. Both sessions used zero RPM trim and the position map revision e1dcdef35ae5; feed drift was <=2 inches for all reviewed volleys.

User approved prioritizing these deliberate trials over older points. Latest good angles are confirmed; explicit aim adjustments are marked approved_adjustment and active at the requested targets, without claiming post-adjustment successful shots. Optional right 2 leftward suggestion has no numeric amount; its recorded aim is retained. Higher-priority approved/confirmed trials supersede older confirmed/candidate observations within 1 inch of folded X/Y before conflict screening. Other older evidence remains. Current map: 74 active position anchors; Left 6 target X 53.0335 supersedes the older nearby 51.8430 observation.

Six unambiguous RPM changes applied: right 9 -50, right 13 +30, right 14 -40, left 1 +30, left 7 +50, left 10 +33. Four conflicting requested RPM adjustments are held: right 2 +30, right 7 +25, right 12 +40, left 16 -50. Their paired perfect settings and original bases are preserved explicitly: right2/left11, right7/left5, right12/left8, left2/left9/left16. All 28 usable trial locations have explicit RPM anchors (held ones use their logged base); 23 older conflicting RPM rows were removed under the established 0.5-inch / >1 RPM rule, protecting held regions. There are now 52 active distance rows. No global Y/RPM formula, new range restriction, or autonomous constant change was made.

| Side / note | Robot X | Robot Y | Aim X old → active | Base RPM old → active | RPM disposition |
| --- | ---: | ---: | ---: | ---: | --- |
| right 1 | 95.2613 | 23.8283 | 53.4964 → 53.4964 | 2919.9798 → 2919.9798 | latest trial |
| right 2 | 84.5300 | 24.7622 | 52.7010 → 52.7010 | 2965.4834 → 2965.4834 | held base pending retest |
| right 5 | 95.7657 | 13.2949 | 52.7838 → 52.7838 | 3124.5149 → 3124.5149 | latest trial |
| right 6 | 75.9182 | 10.9506 | 53.9307 → 53.9307 | 2961.7379 → 2961.7379 | latest trial |
| right 7 | 57.3781 | 12.0084 | 59.6917 → 59.6917 | 2951.3420 → 2951.3420 | held base pending retest |
| right 8 | 44.6615 | 12.0124 | 60.2240 → 60.2240 | 2917.6660 → 2917.6660 | latest trial |
| right 9 | 32.1562 | 13.1219 | 60.5430 → 60.2930 | 3072.3176 → 3022.3176 | latest trial |
| right 10 | 23.1128 | 14.2824 | 59.0000 → 58.5000 | 3114.5663 → 3114.5663 | latest trial |
| right 11 | 10.7242 | 15.1937 | 61.2570 → 61.2570 | 3132.8286 → 3132.8286 | latest trial |
| right 12 | 6.9571 | 15.1334 | 59.6397 → 59.6397 | 3186.2298 → 3186.2298 | held base pending retest |
| right 13 | 10.1108 | 33.0891 | 60.7231 → 60.4731 | 3041.0250 → 3071.0250 | latest trial |
| right 14 | 19.5422 | 31.6480 | 61.0321 → 60.5321 | 2920.8758 → 2880.8758 | latest trial |
| left 1 | 7.6639 | 132.0934 | 59.6676 → 60.6676 | 3195.7390 → 3225.7390 | latest trial |
| left 2 | 24.4914 | 131.7760 | 59.0000 → 59.0000 | 3116.4749 → 3116.4749 | held base pending retest |
| left 3 | 37.5898 | 131.7383 | 58.9678 → 58.9678 | 2971.4818 → 2971.4818 | latest trial |
| left 4 | 59.3811 | 131.2718 | 59.5190 → 59.5190 | 2955.3431 → 2955.3431 | latest trial |
| left 5 | 73.2800 | 130.4184 | 57.5669 → 57.5669 | 2946.4991 → 2946.4991 | held base pending retest |
| left 6 | 88.4850 | 129.5278 | 51.7839 → 53.0339 | 3009.5680 → 3009.5680 | latest trial |
| left 7 | 103.7344 | 128.9132 | 53.4414 → 54.4414 | 3111.8296 → 3161.8296 | latest trial |
| left 8 | 113.5968 | 127.5818 | 57.5484 → 57.5484 | 3174.9062 → 3174.9062 | held base pending retest |
| left 9 | 112.1189 | 112.7575 | 57.0000 → 57.0000 | 3116.4822 → 3116.4822 | held base pending retest |
| left 10 | 101.8277 | 113.4989 | 51.5599 → 51.5599 | 2938.4622 → 2971.4622 | latest trial |
| left 11 | 87.8580 | 117.3110 | 51.7427 → 51.7427 | 2963.3138 → 2963.3138 | held base pending retest |
| left 12 | 76.5561 | 120.7933 | 53.0456 → 54.0456 | 2965.4834 → 2965.4834 | latest trial |
| left 14 | 46.4351 | 129.0072 | 59.2412 → 59.2412 | 2939.4226 → 2939.4226 | latest trial |
| left 15 | 30.0140 | 119.5039 | 59.8738 → 59.8738 | 2915.4252 → 2915.4252 | latest trial |
| left 16 | 12.9820 | 121.2340 | 61.6224 → 61.6224 | 3104.2982 → 3104.2982 | held base pending retest |
| left 17 | 7.6829 | 121.8651 | 59.5799 → 59.5799 | 3106.2857 → 3106.2857 | latest trial |

Removed older RPM rows:
- new Shot(46.16419445533273, 2942.8465596651654, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 18, log seq 22; user delta +25 from 2917.846560; approved +25 compromise Input gap 0.3082 inches.
- new Shot(46.16925397291295, 2942.6312615843985, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 7, log seq 8; user delta +25 from 2917.631262; approved +25 compromise Input gap 0.3031 inches.
- new Shot(46.5237443162072, 2910.8166838957945, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 24, log seq 28; latest accepted base RPM Input gap 0.0514 inches.
- new Shot(46.88835002748305, 2932.4008061418904, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 5, log seq 6; latest accepted base RPM Input gap 0.1186 inches.
- new Shot(47.441966319797466, 2965.1740769964003, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 6, log seq 7; latest accepted base RPM Input gap 0.1661 inches.
- new Shot(49.06839735239671, 2927.249715619263, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 20, log seq 24; latest accepted base RPM Input gap 0.3348 inches.
- new Shot(49.0710438319328, 2927.1993258228467, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 17, log seq 21; latest accepted base RPM Input gap 0.3321 inches.
- new Shot(49.75343855115408, 2914.206317372307, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 8, log seq 8; latest accepted setting Input gap 0.3503 inches.
- new Shot(50.18367848684248, 2914.3242175914656, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 15, log seq 15; latest accepted setting Input gap 0.1957 inches.
- new Shot(51.02373271028418, 2928.66843914999, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 21, log seq 25; latest accepted base RPM Input gap 0.1597 inches.
- new Shot(51.475722761812506, 2956.386328377198, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 15, log seq 17; user delta +20 from 2936.386328 Input gap 0.0920 inches.
- new Shot(52.532376563065775, 2960.861484483087, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 3, log seq 3; user delta +33 from 2927.861484 Input gap 0.2044 inches.
- new Shot(53.04346618247371, 2987.4214565103857, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 4, log seq 4; user delta +33 from 2954.421457 Input gap 0.3067 inches.
- new Shot(53.83001829919574, 3013.7746593704946, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 14, log seq 16; user delta -30 from 3043.774659 Input gap 0.1256 inches.
- new Shot(54.35764501296476, 3081.576929052703, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 12, log seq 12; user delta +33 from 3048.576929 Input gap 0.1660 inches.
- new Shot(56.94034459993495, 3035.1158762785767, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 16, log seq 20; latest accepted base RPM Input gap 0.2558 inches.
- new Shot(57.1560843657078, 3009.2422294617077, 0.4, 0.5, 0.3), // practice 20261205_002328_267 observation 2, log seq 2; user delta -33 from 3042.242229 Input gap 0.4716 inches.
- new Shot(58.61751642846467, 3099.538038462744, 0.4, 0.5, 0.3), // practice 20261204_192202_832 TeleOp seq 9; preserve unadjusted lookup Input gap 0.1257 inches.
- new Shot(58.846408477995325, 3126.899042263737, 0.4, 0.5, 0.3), // practice 20261204_192202_832 TeleOp seq 29; user delta +25; previous 3101.899042 Input gap 0.0199 inches.
- new Shot(62.464613715342686, 3125.0, 0.4, 0.5, 0.3), // 20261203_194657_143_66876fd4, volley 143; previous intake/transfer/feeder: 0.4, 0.5, 0.3 Input gap 0.2243 inches.
- new Shot(67.04809856900903, 3151.026327202772, 0.4, 0.5, 0.3), // practice 20261204_204636_694 observation 16, log seq 18; latest accepted setting Input gap 0.4469 inches.
- new Shot(70.88785709614687, 3200.0, 0.4, 0.5, 0.3), // practice 20261204_212526_024 observation 1, log seq 1; latest accepted setting Input gap 0.1899 inches.
- new Shot(70.91477650951455, 3200.0, 0.4, 0.5, 0.3), // practice 20261204_182355_304 TeleOp seq 9; preserve user-reported perfect setting Input gap 0.1629 inches.

### Suspicious remaining rows — review before disabling

User asked to identify questionable entries before commenting them out. These remain active; no additional cleanup was performed.

| Map | Input | Value | Concern |
| --- | ---: | ---: | --- |
| X fallback | robot X 36.0212 | Aim X 53.0000 | Older requested correction; neighboring rows are 60.0868 at X34.8401 and 59.6811 at X37.7773. Creates a sharp isolated dip. |
| X fallback | robot X 53.2364 | Aim X 58.1234 | Older -2 aim request; neighboring rows are 60.1825 at X52.9662 and 60.0000 at X53.8014. Changes aim by 2.06 inches over 0.27 inches of robot X. |
| Distance | 63.1891 in | 3082.4558 RPM | Older row drops 79.37 RPM only 0.5002 inches beyond deliberate Left7 at 62.6889 in / 3161.8296 RPM. Just outside the automatic 0.5-inch replacement radius. Favor the new trial when reviewing. |
| Distance | 71.5984 in | 3182.1224 RPM | Older row drops 43.62 RPM only 0.5207 inches beyond deliberate Left1 at 71.0777 in / 3225.7390 RPM. Favor the new trial when reviewing. |
| Distance (new adjustment) | 49.4032 in | 2880.8758 RPM | Deliberate Right14 -40 produces a 56.53-RPM drop from the 48.6893-inch row. Retest this requested correction; do not discard it simply for being nonmonotonic. |

These are calibration inconsistencies, not proof that the individual measured shots were wrong. A one-dimensional map may be mixing different Y positions, release angles or ball trajectories. The position-aware overlay still uses the old X curve as its fallback/baseline, so old sharp dips can affect regions without an exact position anchor. Suspect fallback rows are deliberately left unchanged pending user review.

Validation: compilation, 181 position-aim checks, 145 existing shot-table/feed checks, eight builder unit tests, deterministic generator check, and exact verification of all 28 active trial aim/RPM anchors passed. Four too-close records stay excluded.

## Five flagged rows disabled pending retest

User approved commenting out all five reviewed entries: X-fallback robot X36.02119265578863 -> aim53.0; robot X53.236367533526085 -> aim58.123449270918435; distance49.40315729781082 -> RPM2880.8757817696105 (deliberate Right14); distance63.18908601454023 -> RPM3082.455807454073; distance71.59839676550351 -> RPM3182.122395383681. Original rows and provenance remain in Java comments. Current active counts are 82 X-fallback rows and 49 distance rows. Lookup now interpolates across these locations.

Right14's approved position-aim adjustment remains active; only its RPM row is disabled. Position-aware TeleOp aiming remains enabled with 74 anchors. Removing X-fallback rows changes the local baseline away from anchors, while exact position anchors retain their targets. Shared autonomous X/RPM map interpolation is also affected; autonomous constants are unchanged. The source ledger records Right14 RPM as disabled so the old applied value is not mistaken for an active setting.

## TeleOp start-only shooting gates

User requested that movement or turning after the initial shot must not close the gate. TeleOp now checks aim/reachability, nominal distance, chassis motion/settling and turret startup before initial feeding, including during gate preparation. Once the sequence reports actual feeding started, those start checks cannot interrupt the active volley. Existing timed completion, explicit X, reverse and OpMode Stop still end feeding normally. Optional shot-pass policy remains independent and unchanged; its default is still false. Autonomous is unchanged.

The intake permission-wait pause cannot override an active feed. When a volley ends while RT is held and conditions are blocked, all feed motors/gate wait for the next permitted start; the approved held-RT restart behavior remains. Releasing RT during an actual feed retains the existing finish-volley behavior. Telemetry labels starting-shot aim/motion gates and distinguishes FINISHING VOLLEY from CHECKING START CONDITIONS. Logged fire_permitted now includes permission to finish an active feed even while initial aim/range/motion gates would fail; use sequence_phase when interpreting this.

Validation: compilation, ShotTable2026Test166 and ShotPassLimit2026Test34 checks passed. Tests exercise the actual TeleOp updateShotPermission path for blocked starts, gate-preparation cancellation, committed feed through permission loss, open gate/motor output, trigger release, timed close, held-trigger recovery and X/reverse cancellation.


December10 elapsed-time aim trial: user explicitly restored OUTER_LOOP_KP0.43 and constant TELEOP_MAP_AIM_X_OFFSET_INCHES=-0.5 on the currently selected checkout. ENABLE_ELAPSED_AIM_X_OFFSET=true, ELAPSED_AIM_X_OFFSET_INCHES=-4.0, ELAPSED_AIM_RAMP_SECONDS=60. Automatic Pickles2026Teleop applies final field-X offset after map/visual constraints: -0.5 at Play, -2.5 at30s, -4.5 at60s+, linear ramp, no time jump. Timer is an instance field cleared atInit and seeded System.nanoTime atPlay; static pose-only calculation defaults elapsed0. Explicit time overload supports tests. Manual pinned aim remains final; automatic reference includes correction. RPM/feed/Y/held-RT/committed volleys unchanged. Autonomous receives no elapsed correction; shared P remains0.43. CONFIG captures scalar settings; existing match_t_ms, actual targetX and source TELEOP AIM X OFFSET record applied behavior. Diagram has TeleOp elapsed seconds input. This is an operator-selected compensation experiment, not a localization fix. Disable ENABLE_ELAPSED_AIM_X_OFFSET for constant-only aim; set constant0 to restore prior map.

December10 follow-up: user increased ELAPSED_AIM_X_OFFSET_INCHES to-6.0 (from-4.0), same60-second linear ramp. Constant-0.5 unchanged: total-0.5 atPlay,-3.5 at30s,-6.5 at60s+. P0.43 unchanged; diagram regenerated.

December10 latest gradual trial: total AimX correction reaches-8.0in at120s, including the constant-0.5. Thus ELAPSED_AIM_X_OFFSET_INCHES=-7.5 and ELAPSED_AIM_RAMP_SECONDS=120. Linear fromPlay, holdsafter120s: total-0.5 at0,-2.375 at30,-4.25 at60,-6.125 at90,-8 at120+. Replaces earlier60s ramp. BothTeleOphalves;autonomousunchanged;P0.43retained.

December10 user disabled gradual compensation to diagnose localization: ENABLE_ELAPSED_AIM_X_OFFSET=false. Constant TELEOP_MAP_AIM_X_OFFSET_INCHES=-0.5 retained; stored-7.5/120s ramp inactive. Pod offsets unchanged pending confirmation of measurements/reference origin. Diagram regenerated.


December11 localupperRPM adjustment: user requests+50 at37.5898,131.7383, smoothlyblended. ENABLE_UPPER_LOCAL_RPM_TRIM=true;centerfieldsUPPER_LOCAL_RPM_ROBOT_X/Y,amountUPPER_LOCAL_RPM_TRIM50,radiusUPPER_LOCAL_RPM_RADIUS_INCHES6. Correction=50*smoothstep(1-distance/6), clampedunitradius: +50atcenter,+25at3in,0at6in/outside; upperfieldonly. Added after the existing recorded-position RPM blend ratherthan inserting another normalized row, so center achievesexact+50relativeoldprofile and nearbyprotectedanchors donotdilutenewcorrection. ExistinglookupPositionRpmTrim API wrapsunchangedrecordedblend plusnewcorrection; consumesnormalTeleOp once, updatesbase/actual/mapreferenceRPM andexistingpositionRPMsource. Aim/Y/feed unchanged; manualRPMfinalbypasses; lowerfieldunchanged; map/positiontrimoff alsooff. CONFIGcapturesparameters; diagrammodel/regeneratedviewincludespatch. RollbackENABLE_UPPER_LOCAL_RPM_TRIM=false.


December11 secondlocalupperRPMtrial: +50at17.989,131.58,6inradialcubicsmoothstep(+25at3in,0at6in/outside),ENABLE_UPPER_LEFT_LOCAL_RPM_TRIM andUPPER_LEFT_LOCAL_RPM_* fields. AddedonceafterexistingrecordedblendalongsideindependentX37.5898patch; circlesdo notoverlap. Userexplicitlyapprovedretiringold−50RPMrowat19.5785138,129.3852558 (~2.7inaway); commentedhistoricalreferenceonly,excludedfromactivearray. Preventsoldnegativepocketfightingnewcorrection. Lowerfield/aim/feedunchanged;manualRPMremainsfinal;CONFIGscalarsettingsanddiagramupdated. Disableindividualflagfortrialrollback;retiredrowrequiresintentionalrestore.


December11 lowercorner AimX adjustment: LOWER_LOCAL_AIM_ENABLED=true,center14.96/5.4083,LOWER_LOCAL_AIM_X_OFFSET=-1.0,radius6in. Additivecubicsmoothstepof1−distance/6 afterpicture/corner/fieldtrims:−1atcenter,−0.5at3in,0at6in/outside. Physicallowerhalfonly,nomirroring. KeepsRPM/Y/feed andexistingcorrectionrows. Manualfinalaim bypasses;normalactual/referenceAimXandvisualreasonLOWER_LOCAL_AIM/logsourceincludeit. ParametersvalidatedatInit/live;CONFIGscalarsanddiagramupdated. Disableflagforrollback.

December11 user requested singleballbonus25RPM. Currentcode75.0 changedto25.0; feeder0.60 retained, multi-ballmaps/RPM/powersandcontrollerrecoveryunchanged. SelectedTeleOpRPMbeforeholding includesbonusonlywithtrackedcount1; manualfinalRPMbypasses. Diagramdataregenerated.

December11 upperlocalAimX correction: UPPER_LOCAL_AIM_ENABLED=true,center26.612/135.3118,offset−1in,radius6in. Additivecubicsmoothstepafterexistingpicture/fieldcorrections:−1center,−0.5at3in,0at6in/outside. Upperhalfonly,lowerlocal14.96/5.4083preserved. RPM/Y/feedunchanged;manualfinalaimbypasses. CONFIGscalarfields,reasonUPPER_LOCAL_AIM,diagramupdated. Disableflagforrollback.

December11 approved lower-right Aim X corrections: +1fieldX at (94.8,15.315) and (86.937,10.965). LOWER_RIGHT_LOCAL_AIM_ENABLED=true; shared radius6 and offset+1, independent physical lower-field centers. Add sum of two cubic smoothUnit(1-distance/6) patches after all picture/local corrections. Centers9in apart, so each receives exact+1; fade+.5 at3in (away from other patch), zero6in from each; overlapping tails sum smoothly. No upper mirror/RPM/targetY/feed changes. Actual TeleOp solution/reference/source include LOWER_RIGHT_LOCAL_AIM, manual final override still wins. Scalar CONFIG captures centers/radius/offset/flag; Init validates finite lower-field centers/positive radius. Explorer builder and JS mirror rule and generated HTML refreshed; Java integration checks plus Java/JS parity include these points. Rollback flagfalse.

December11 follow-up: user requested the same +1fieldX at matching upper positions (94.8,128.685) and (86.937,133.035). MIRROR_LOWER_RIGHT_LOCAL_AIM_TO_UPPER=true folds physical upper Y as144−Y only for these two patches. Same6in cubic fade, lower patches preserved, RPM/targetY/feed unchanged. Switchfalse disables only upper mirroring; existing masterflag controls both. ScalarCONFIG and visualizer mirror the new policy; integration and Java/JS parity include upper centers and fades. Supersedes the previous lower-only scope.

December11 latest user revision: LOWER_RIGHT_LOCAL_AIM_X_OFFSET reduced from1.0 to0.5, affecting all four lower/upper mirrored centers. Six-inch cubic blend retained: +0.5at centers,+0.25at3in away from other patch,zero at6in. Existing flags, other map corrections, RPM/feed and targetY unchanged. Diagram regenerated and integration expectations updated.

December11 latest revision: upper two mirrored centers restored to +1fieldX using independent UPPER_RIGHT_LOCAL_AIM_X_OFFSET=1.0; lower centers retain LOWER_RIGHT_LOCAL_AIM_X_OFFSET=0.5. Shared6in smooth fade/mirror flag retained. New finite scalar validated/CONFIG-reflected, diagram and Java integration updated. RPM/Y/feed unchanged.

December11 upper-center local Aim X: user X61.8726 resolves to existing upper wall point Y133.7787 (folded anchor10.2213). UPPER_CENTER_LOCAL_AIM_ENABLED=true,center61.8726/133.7787,offset+0.5,radius6. Added after picture/other corrections via cubic smoothUnit(1-distance/6); exact+0.5 at center,+0.25 at3in,zero6in/outside. Physical upper only; lower mirror/RPM/targetY/feed unchanged. Manual final override still wins; actual/reference/source include UPPER_CENTER_LOCAL_AIM. ScalarCONFIG/Initvalidation/diagram and Java-JS parity updated. Disable new flag for rollback.

December11 user rollback: LOWER_RIGHT_LOCAL_AIM_ENABLED=false and UPPER_CENTER_LOCAL_AIM_ENABLED=false. Disables all five recently adjusted physical positions (two lower nearX94.8/86.937, two matching upper, and upper61.8726/133.7787). Underlying earlier aim map is used without those additions; stored centers/amplitudes retained only as inactive references. Earlier14.96lower/26.612upper corrections, RPM tuning, feed settings and shooter readiness improvements retained. Turret smoothing remainsOFF per prior request. Diagram regenerated; integration fixtures explicitly restore disabled defaults after exercising opt-in trial logic.

December11 approved RPM revision: upper/lower explicit distance curves raise valleys to no more than10RPM below preceding peak (13rows; sharedSHOTS unchanged). Physical lower62.665/8.035 net+40RPM: valley repair already adds30, so LOWER_CENTER_LOCAL_RPM_TRIM10 yields final3032.317337487. Lower92.9981/14.6821 +50 ->3103.647206010148. ENABLE_LOWER_LOCAL_RPM_TRIMS=true,6in cubic fade, additive after historical position trim to avoid dilution by protected zero rows; center/radius/gains validateInit, scalarCONFIGautomatic and actual/referenceRPM reflect changes. Upper receives valley repair only; no mirroring of new local overlays. Aim/feed/manual/heldRPM/autonomous constants unchanged. Diagram/parity updated. See scripts/RpmBlendAndValleyRepair_20261211.md for old/new rows and rollback scope.
