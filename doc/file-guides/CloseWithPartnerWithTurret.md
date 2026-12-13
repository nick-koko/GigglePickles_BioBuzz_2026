# CloseWithPartnerWithTurret

Owner: BioBuzz autonomous/pathing (2026 autonomous sequencing, Pedro paths, turret integration).

Source: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/CloseWithPartnerWithTurret.java`.
Driver Station: **Start Close With Partner With Turret**, Autonomous / Comp.

Setup telemetry is written directly in `onWaitForStart()`: alliance, the team's HTML greeting/color, and the selected plan before diagnostics, with blank lines between groups. Automatic mode shows its help deadline; manual mode shows Up=Help Far/Down=Trust Partner and the Left/Right partner delay. There is no Y option. Running telemetry shows diagnostics without repeating the setup greeting/options. Controls, strategy and logging are unchanged.

## Default automatic vision plan

`USE_HIVE_VISION_WAIT=true` selects one automatic plan, captured at Play. No help/trust choice is needed during Init; strategy/delay D-pad inputs are ignored in this mode. X=Blue and B=Red still select alliance.

1. Shoot preloads at the 270-degree starting pose.
2. Pick up from the garden with the existing full-load interruption/retry logic.
3. Follow the looping garden exit to CLOSE `(42.924,14.3419,250 degrees)` and wait for fresh NEAR-face UP, continuously confirmed for `HIVE_UP_SETTLE_SECONDS=0.10`.
4. If UP settles by `PARTNER_HELP_DEADLINE_SECONDS=23.0` **after Play**, follow the tested CLOSE shooting / near-flower / optional final CLOSE shot / park sequence. The team's current `LATEST_FINAL_CLOSE_SHOT_START_SECONDS=25.0` remains in effect.
5. Otherwise select `HELP_SHOT_2_FAR_RPM`, follow `closeToFarShooting()` through the left X=35 corridor to `(35,120,117 degrees)`, shoot, and use `parkingFromFar()`. No flower pickup follows this timeout branch.

The 23-second clock is anchored to Play, not preload completion or arrival at the shooting spot. UP already confirmed by the deadline may finish only its remaining 100ms confirmation; any loss or changed streak timestamp during grace selects FAR immediately. First confirmation after the deadline cannot earn grace. If the wait is reached after the deadline without qualifying current UP, it releases immediately to help. This governs the partner wait; it does not interrupt a path that is still active before arrival. After confirmed UP chooses CLOSE, the choice stays latched through that branch and does not later divert at 23 seconds.

DOWN, missing tags, stale/frozen frames, wrong face/alliance/pipeline, and UP first confirmed after the deadline all select FAR help at timeout. The code does not interpret missing tags as proof of DOWN. Limelight remains a required mapped dependency; disabling vision strategy does not hide missing hardware.

`HIVE_WAIT_START`, `HIVE_WAIT_END`, and `PARTNER_STRATEGY_DECISION` record the deadline, evidence, result and selected branch. Driver Station telemetry and the match log plan distinguish `AUTO_VISION_HELP` from manual plans. The new transit and direct FAR parking use the same corridor/parking geometry as Close Alone; the six seconds remaining after the default deadline must be verified on the field for transit, aiming, feeding and parking.

## Manual strategy when vision is disabled

Set `USE_HIVE_VISION_WAIT=false` before Play to use the existing choices:

- D-pad Up: Help Far — preloads, garden, FAR shot, near flower, CLOSE shot, park. The existing 4.75-second close-shot delay remains.
- D-pad Down: Trust Partner — preloads, garden, CLOSE shot after the selected timer, near flower, optional final CLOSE shot, park.
- D-pad Left/Right adjusts the manual partner timer. `DEFAULT_PARTNER_DELAY_SECONDS=17.0` is measured from preload feeding completion; `MAX_PARTNER_DELAY_SECONDS=25.0` is only the adjustment limit. These settings do not control automatic vision mode.

## Geometry and shooting

Both plans preserve the current garden coordinates, loop departure control, intake/feeder speeds, shot RPM flags, startup checks, 0.8-second feed-relative departure delays, logging and validated autonomous handoff. Turret aiming runs continuously. Fixed RPMs remain per-opmode/per-volley; see [the per-shot RPM guide](AutonomousShooterRpm2026.md).

Manual Help and Trust use their original routes. `closeToFarShooting` is an additional curve from CLOSE using controls `(35,20)` and `(35,85)`; FAR parking is a line to `(13,95.3931,0 degrees)`. Shooting headings remain FAR=117 and CLOSE=250. Reaching four balls can interrupt collection earlier than the nominal visualizer endpoint.

## Checks and visualizer exports

`HiveUpWait2026Test` covers the hard Play-relative deadline, stale/wrong-face/late-UP fallback, actual command adapter, route joins and no-flower timeout branch. `PerShotRpm2026Test` exercises both automatic and manual branches with distinct RPMs. Existing `PartnerTurretAuto2026Test` retains the broader manual geometry checks, including the previously identified near-flower parking start mismatch.

The exporter includes automatic `AutoVision` variants for settled partner UP (with/without the optional final shot) and `HelpFarAtDeadline`. Keep only NoGardenRetry files in `pedro_paths`. Manual Help/Trust exports remain available with their existing names. `.pp` timing cannot predict camera release; the runtime wait is omitted from fixed visualizer delays.

## Shot-start scheduling and early gate opening

All three competition turret autos use `AutonomousShotCoordinator2026` to evaluate turret readiness and request the shot in the same command update. This removes the old nested readiness/logging/shot-start command steps. Per-shot departure delays remain measured from actual feed start, and feeding/boost/completion continue independently after departure.

The gate opens during autonomous Init, with all three feed motors stopped. At later shooting locations, gate preparation overlaps hive checks, existing `settleBeforeShot(...)` pauses, and turret aiming once the chassis is effectively stopped. Defaults in `AutonomousShotCoordinator2026` are translation <=2 in/s and rotation <=10 deg/s. Driving, collection, parking, invalid velocity, resumed movement before feeding, cancellation and Stop clear early preparation. Preparation never starts the flywheel, feeding, boost, or a volley. Actual shot permission still uses the existing turret/readiness/hive rules; these speed limits govern early opening only.

`ShotSequenceController2026` preserves the first actual gate-open command timestamp across idle preparation and shot start. The usual 0.10-second gate delay only waits for time that has not already elapsed. Without an earlier command, the normal full gate wait remains. Logs include `AUTON_GATE_PREOPEN`, inactive phase `AUTON_GATE_PREOPEN`, and the existing actual gate/feed timestamps. The coordinator's config is captured in the autonomous logs. Its Init and arrival preopen flags can independently disable early opening. Normal TeleOp and shot-test gate behavior are unchanged.

Turret ready tolerance is an angle, not a fixed time: `TurretSubsystem2026.READY_TOLERANCE_DEGREES`, speed <=15 deg/s, and three consecutive ready loops. The existing per-opmode 0.75-second aim timeout remains. TeleOp instead uses its own 8-degree starting-shot error limit plus chassis motion checks. Consult current source for live/default tolerance changes.

The automatic helper now uses `waitForUpOrTimeoutWithUpGrace` with the unchanged Play-relative help cutoff. UP confirmation defaults to 100ms. The manual Trust timer-only helper remains timer-only and cannot be extended by vision. Geometry, RPMs, feed/departure timing, final-shot cutoff and parking settings are unchanged.

FAR help shots after a CLOSE timeout now use `AutonomousShotCoordinator2026.farHelpShot`. At the FAR shooting pose, confirmed current UP permits feeding; fresh frames without tags wait up to `FAR_HELP_MAX_WAIT_SECONDS=1.0`, then skip feeding and park with inventory retained. Unavailable/stale/frozen vision retains the shoot-anyway exception. Shot requests at or after `FAR_HELP_LATEST_SHOT_SECONDS=27.0` since Play are skipped even with UP or unavailable vision. Existing global park deadlines may interrupt sooner. The decision is rechecked during turret readiness, before the shot request; feed-relative departure timing resumes normally after a request. These configurable settings live in AutonomousShotCoordinator2026. `FAR_HELP_SHOT_DECISION` logs WAIT, SHOOT_UP, SHOOT_UNAVAILABLE or PARK.
