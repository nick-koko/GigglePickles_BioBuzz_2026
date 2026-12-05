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
