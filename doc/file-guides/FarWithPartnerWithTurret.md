# FarWithPartnerWithTurret

Owner: BioBuzz autonomous/pathing.

Source: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/FarWithPartnerWithTurret.java`.
Driver Station: **Start Far With Partner With Turret**, Autonomous / Comp.

Setup telemetry is written directly in `onWaitForStart()`: selected D-pad Up/Down partner option and Left/Right first-shot delay, then alliance, the team's HTML greeting/color, and Plan, with blank lines between groups. Diagnostics follow these driver rows. Running telemetry shows diagnostics without repeating the setup greeting/options. Controls, timing and logging are unchanged.

Separate turret version of `FarWithPartner`; the original opmode is unchanged. Requires turret TRACKING at Init. Alliance selection is X=Blue/B=Red. Shared hardware mapping, shooting, logging, startup readiness, turret alignment and validated handoff follow the other turret autos. Current defaults are fixed RPMs (`USE_SHOT_MAP=false`, `USE_DISTANCE_BASED_RPM=false`, first fixed override=true).

## Sequence and controls

- Start `(62.5,132,90 degrees)`. Shoot the opening volley here without following a chassis path. `waitForHiveUpOrPartnerTimeout()` retains the FAR-face check, 0.10-second UP confirmation and the selected timer fallback measured from Play. D-pad left/right changes that delay (default 10 seconds). Shooter startup and turret readiness still apply.
- D-pad down (default): opening shot, far-flower pickup and shot at `(46.22,128.8,90 degrees)`, park at `(13,119,0 degrees)`.
- D-pad up (Partner Preloads Only): same two FAR volleys, then the CLOSE flower before the garden. Return to CLOSE `(42.924,14.3419,250 degrees)` and perform the local positive-UP check described below.
- CLOSE UP: shoot the close-flower load, collect from the garden, shoot at CLOSE again, park. No second Limelight check before the garden volley. `LATEST_FINAL_CLOSE_SHOT_START_SECONDS=28.0` is the current testing cutoff for finishing collection and choosing that shot. The separate 27-second forced-parking deadline still takes priority, so this does not permit shooting past 27 seconds.
- CLOSE not confirmed UP: cross the X=35 corridor to FAR `(35,120,117 degrees)`, shoot that load, park immediately. Skip the garden.

The opening location has changed; its existing `SHOT_1_PRELOAD_RPM=2945` is retained for tuning at Start. The other existing fixed targets are unchanged. `SHOT_3_FAR_FALLBACK_RPM=2945` is independent of the Far-flower and CLOSE targets. See [per-shot RPM selection](AutonomousShooterRpm2026.md).

## CLOSE hive decision

`waitForCloseHiveUpOrTimeout()` checks `Face.NEAR` after arriving at CLOSE. `CLOSE_HIVE_MAX_WAIT_SECONDS=4.0` is the local search window; `CLOSE_HIVE_UP_SETTLE_SECONDS=0.10` requires continuous fresh UP. Fresh settled approach evidence can release immediately. DOWN, UNKNOWN, stale frames, wrong face/alliance, or UP that cannot complete its permitted confirmation streak select FAR. Historical face state cannot authorize shooting. This check is independent of `USE_HIVE_VISION_WAIT`, which controls only the opening wait. It logs `CLOSE_FLOWER_HIVE_CHECK_START`, `CLOSE_FLOWER_SHOT_ROUTE` and cancellation. See [the shared hive wait guide](HiveUpWait2026.md).

## Collection and delayed flower raise

Keep the flower mechanism down while shooting at the Far flower. Both flower departures now follow the next path directly, with no separate retreat segment in nominal, early-full, normal-parking or deadline-parking routes. `raiseFlowerAfterDelay()` runs a `Delay(FLOWER_RAISE_DELAY_SECONDS)` followed by `moveUp()` in parallel with the departure. Its default is 0.5 seconds, matching Close Alone. It measures time from the departure command, not distance or progress into another path. It logs `FLOWER_RAISED_AFTER_DELAY`; command interruption cancels the pending raise. The old retreat-distance and raise-clearance settings are removed.

The latest visualizer update changes the Far-flower control to `(53.1205,113.1974)` and the direct `throughHive` endpoint to `(55.9669,45.3394,90 degrees)`, holding 90 degrees throughout transit. Transit raises the mechanism after 0.5 seconds. The following CLOSE-flower approach ends at `(13,48.5,180 degrees)` using controls `(43.0029,33.8946)` and `(36.8512,49.0427)`, rotating from 90 to 180 degrees by progress 0.4093.

Keep the flower mechanism UP at the start of the CLOSE-flower approach. Its dedicated `closeFlowerApproachPath` callback lowers it at `CLOSE_FLOWER_LOWER_PROGRESS=0.42`, just after the planned turn, at 42 percent of path distance completed. Pedro 2 uses distance completion for this callback, not raw Bezier t; the 22:46 run lowered around t=0.525 and 26 inches from pickup. This is path-progress based, not a new blocking wait or a measurement of actual heading completion. It logs `CLOSE_FLOWER_LOWERED` with actual progress, distance and heading. Init rejects a lowering progress before 0.4093 or after 1.0. The callback belongs only to this approach; an early full-load departure does not lower the servo at approach entry.

The CLOSE-flower return retains Close Alone's control/end and timing, with this opmode's updated pickup start: `(13,48.5,180 degrees)` through `(36.8512,30)` to `(42.924,14.3419,250 degrees)`, with linear heading and the parallel 0.5-second raise. It deliberately preserves that nominal curve when contact ends collection slightly short of the flower target. If four balls arrive while still on the FAR side of transit, the actual-pose corridor escape remains available instead.

After the CLOSE shot, the garden approach uses the existing garden controls and endpoint `(7.5,6.33,270 degrees)` directly. Garden retry and looping departure retain their tuned geometry and timeouts. `collectUntilFull` interrupts the whole collection/wait/retry when four balls register. Garden departures and Far transit/parking routes reanchor to the actual pose without inserting a retreat segment.

The Far-flower approach retains `.endAfter(2.5)` and its existing 0.2-second delay before lowering the flower mechanism. The CLOSE-flower approach still has a `// TODO: Add a timeout...` comment. All shots retain their current 0.75-second feed-start departure delays and the shared feed duration.

## Garden obstruction recovery

`gardenAndFinalCloseShot()` is wrapped by `guardGardenRecovery`. `ENABLE_GARDEN_RECOVERY=true` enables detection only after entering the garden phase in Partner Preloads Only. The guard remains active during the shot return and parking. The default two-volley strategy does not enter this guard. Nominal paths and the existing garden retry remain the normal route.

- Chassis detection requires Pedro busy, more than `GARDEN_ARRIVAL_DISTANCE_INCHES=3` from the destination, and less than `GARDEN_STUCK_DISTANCE_INCHES=0.5` translation and `GARDEN_STUCK_ANGLE_DEGREES=5` heading change over `GARDEN_STUCK_WINDOW_SECONDS=0.75`. Heading differences wrap correctly. Four counted balls let collection cancellation take priority.
- Positive commanded intake RPM arms a stall check. Allow `GARDEN_INTAKE_STARTUP_SECONDS=0.4`, then require measured speed below `GARDEN_INTAKE_STALL_RATIO=0.25` of command for `GARDEN_INTAKE_STALL_SECONDS=0.35`. Intentional capacity stops reset this check.
- The approach's existing 4.5s timeout also triggers recovery. `GARDEN_SHOOT_RETURN_TIMEOUT_SECONDS=3` bounds the return and `PARK_TIME_REMAINING_SECONDS` bounds a parking attempt.
- First obstruction cancels the whole garden/return routine, follower and shot callbacks, closes the gate, and stops collection while preserving tracked inventory. `backOutOfGarden()` follows a line opposite the actual intake heading at `GARDEN_RECOVERY_BACKUP_POWER=0.35`, up to `GARDEN_RECOVERY_BACKUP_INCHES=6`, clamped to a 6.5-inch field inset. Its `GARDEN_RECOVERY_BACKUP_SECONDS=1` deadline breaks following. Only the intake reverses for `GARDEN_RECOVERY_REVERSE_SECONDS=0.5`, through the existing `runOnlyIntakeReverse()` output mode. Transfer/feeder stay stopped. The full reverse pulse is retained if the backup arrives early.
- At least 0.5 inches of measured backup displacement permits the escape route. With positive tracked count and time before the final-shot cutoff, reanchor the existing CLOSE-return geometry, shoot only within 3 inches of the shooting pose, and park. Empty inventory or insufficient time goes to park from the actual pose. No new hive check is added after the prior successful CLOSE shot.
- A failed backup, second obstruction, or invalid pose stops drive, intake stages and shooter. There is one recovery attempt for the opmode, including deadline parking after garden entry. The global parking deadline may interrupt the backup, clearing reverse before its parking command starts.
- Init validates all recovery thresholds. Status appears in running telemetry. `GARDEN_OBSTRUCTION` logs pre-stop command/measured RPM, stage, pose and count. Backup start/end, skipped shot and terminal stop have dedicated events. These adjustable thresholds require robot testing.

`GardenRecovery2026Test` checks detection windows, movement/turn exemptions, commanded stops, startup allowance, actual isolated reverse/gate outputs, backup geometry, failed/successful backup, cancellation, inventory preservation and the one-attempt limit. Static `.pp` exports traverse the nominal guard input and omit runtime obstruction routes.

## Global parking deadline

`ParkDeadlineCommand` wraps all startup, waits, pickups, retries, hive checks, aiming and feeding. At `AUTON_DURATION_SECONDS - PARK_TIME_REMAINING_SECONDS` (30 - 3 = 27 seconds after Play), it cancels the active routine before it advances, breaks Pedro following, cancels shot/boost/callbacks, stops shooter/intake/transfer/feeder, and starts one actual-pose parking command. Already parking/done is left alone. Stop cancels without launching parking.

Deadline parking starts directly from the actual pose and uses the left or right corridor, crossing above the hive. Its flower raise also waits 0.5 seconds; the interrupted routine cannot issue its previous delayed command later. This can preempt a late fallback or garden volley. Three seconds remaining is an attempt to park, not a guarantee of traversing the field or escaping an obstruction. Logs include `AUTON_PARK_DEADLINE` and `FLOWER_RAISED_AFTER_DELAY`.

## Path exports and checks

The exporter produces six nominal branches: default two-volley park, four UP/garden retry/final-shot combinations, and FAR fallback/skip garden. The review folder keeps only the four variants without a garden retry. There is no opening drive line. `followFromCurrent` supplies nominal chains for export; runtime early-full/deadline geometry starts from the measured pose. Old unused path methods remain available in the visualizer section but are not scheduled.

`FarPartnerTurretAuto2026Test` checks geometry, joins, turret reach, direct departures, the updated return start with Close Alone controls/heading, delayed raise execution, the actual registered one-shot lowering callback, remaining distance and parking cancellation. Its timer checks shift the real monotonic mark rather than sleeping. `HiveUpWait2026Test` checks the actual local camera adapter and conservative routing. `PerShotRpm2026Test` checks each branch's fixed targets; `test_far_partner_turret_routes` checks exported path/shot order, the pasted controls and absence of retreat segments. New routes and Start-shot tuning still require robot testing.

## Shot-start scheduling and early gate opening

All three competition turret autos use `AutonomousShotCoordinator2026` to evaluate turret readiness and request the shot in the same command update. This removes the old nested readiness/logging/shot-start command steps. Per-shot departure delays remain measured from actual feed start, and feeding/boost/completion continue independently after departure.

The gate opens during autonomous Init, with all three feed motors stopped. At later shooting locations, gate preparation overlaps hive checks, existing `settleBeforeShot(...)` pauses, and turret aiming once the chassis is effectively stopped. Defaults in `AutonomousShotCoordinator2026` are translation <=2 in/s and rotation <=10 deg/s. Driving, collection, parking, invalid velocity, resumed movement before feeding, cancellation and Stop clear early preparation. Preparation never starts the flywheel, feeding, boost, or a volley. Actual shot permission still uses the existing turret/readiness/hive rules; these speed limits govern early opening only.

`ShotSequenceController2026` preserves the first actual gate-open command timestamp across idle preparation and shot start. The usual 0.10-second gate delay only waits for time that has not already elapsed. Without an earlier command, the normal full gate wait remains. Logs include `AUTON_GATE_PREOPEN`, inactive phase `AUTON_GATE_PREOPEN`, and the existing actual gate/feed timestamps. The coordinator's config is captured in the autonomous logs. Its Init and arrival preopen flags can independently disable early opening. Normal TeleOp and shot-test gate behavior are unchanged.

Turret ready tolerance is an angle, not a fixed time: `TurretSubsystem2026.READY_TOLERANCE_DEGREES`, speed <=15 deg/s, and three consecutive ready loops. The existing per-opmode 0.75-second aim timeout remains. TeleOp instead uses its own 8-degree starting-shot error limit plus chassis motion checks. Consult current source for live/default tolerance changes.

The garden-return pause is currently `settleBeforeShot(0.25)`; gate opening overlaps that pause. Its prior 0.75-second duration is not restored.

All vision waits now use 100ms UP confirmation and same-streak bounded grace. The opening helper uses `waitForUpOrTimeoutWithUpGrace` with the original Play reference and selected timer fallback. The local CLOSE check uses `startSnapshotCheckWithUpGrace` with its four-second search window. At most the remaining 100ms is granted to UP already confirmed by the deadline; lost/stale/wrong-face confirmation or a changed streak timestamp ends grace immediately. No-UP and timer-only waits keep their existing timeouts; global forced parking still takes priority.

Shot-to-departure delay is now 0.75 seconds from actual feed start at every shot call site in this opmode, including fallback shots. Each call retains its explicit value for per-shot adjustment. Feeding continues for its separately configured duration. This change adds 0.25 seconds per departure compared with the previous 0.5-second setting.

FAR help shots after a CLOSE timeout now use `AutonomousShotCoordinator2026.farHelpShot`. At the FAR shooting pose, confirmed current UP permits feeding; fresh frames without tags wait up to `FAR_HELP_MAX_WAIT_SECONDS=1.0`, then skip feeding and park with inventory retained. Unavailable/stale/frozen vision retains the shoot-anyway exception. Shot requests at or after `FAR_HELP_LATEST_SHOT_SECONDS=27.0` since Play are skipped even with UP or unavailable vision. Existing global park deadlines may interrupt sooner. The decision is rechecked during turret readiness, before the shot request; feed-relative departure timing resumes normally after a request. These configurable settings live in AutonomousShotCoordinator2026. `FAR_HELP_SHOT_DECISION` logs WAIT, SHOOT_UP, SHOOT_UNAVAILABLE or PARK.
