# FarWithPartnerWithTurret

Owner: BioBuzz autonomous/pathing.

Source: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/FarWithPartnerWithTurret.java`.
Driver Station: **Start Far With Partner With Turret**, Autonomous / Comp.

Separate turret version of `FarWithPartner`; the original opmode is unchanged. Requires turret TRACKING mode at Init. Hardware mapping, alliance X=Blue/B=Red, shared shot map, logging, startup readiness, bounded turret alignment, and validated handoff follow the other turret autos. `USE_SHOT_MAP=true`, regression=false, first fixed override=false. Hive vision observes state; the first-shot wait remains timer-only.

- Start: `(63,134,270Â°)`, one inch higher in Y than the original far auto.
- D-pad down (default): delayed far preload shot at `(35,120,125Â°)`, far flower pickup and shot at `(45.716,128.8,90Â°)`, park at `(13,119,0Â°)`.
- D-pad up (partner preloads only): same two far volleys, garden, close shot, near flower, optional final close shot, park.
- D-pad left/right: first-shot delay from Play, default 10 seconds. Final close-shot cutoff remains 21 seconds.

The far-flower volley does not have a path to a second shooting spot. It shoots where collection ended, including an early four-ball exit. The flower mechanism remains down throughout aiming and feeding. Departure first backs away six inches along the intake axis without rotating; the mechanism raises after four inches of measured displacement. The clearance request runs in `onUpdate` and cannot hold up a path timeout if the robot is stuck. These distances are configurable as `FLOWER_RETREAT_INCHES` and `FLOWER_RAISE_CLEARANCE_INCHES`; nominal `.pp` poses show the default distances.

The garden route leaves the flower, uses the existing right-side transit corridor, then approaches `(7.5,6.33,270Â°)` with the close-turret garden control points. Retry and looping close-shot exit match `CloseWithPartnerWithTurret`. The overall approach timeout is 4.5 seconds, including flower retreat and corridor transit; collection and retry waits retain the original values. `collectUntilFull` wraps the entire approach/wait/retry. Four balls interrupt any remaining pickup commands. The next close-shot path is built from the actual pose; an early full load never requires driving to the garden endpoint first. If full before clearing the flower, that departure still backs away before rotating/raising.

Normal parking preserves the existing far-auto parking curves, reanchored to the actual departure position. A late near-flower departure also backs away before raising. Normal shots retain independent 0.8-second departure delays and the shared feed duration.

## Global parking deadline

`ParkDeadlineCommand` wraps the whole scheduled routine, including initial turret readiness, startup, partner waits, collection, retries, alignment, and feeding. At `AUTON_DURATION_SECONDS - PARK_TIME_REMAINING_SECONDS` (30 - 3 = 27 seconds after Play), it checks before advancing the old command, cancels it, explicitly breaks Pedro following, cancels feed/boost and pending after-feed callbacks, stops shooter/intake/transfer/feeder, and starts one parking command. Already parking or done is left alone. Stop cancels the wrapper without launching parking.

Deadline parking is built from the current pose. With the flower down, it first retreats along the intake axis. Below Y=110, it stays in the left or right corridor and then crosses to the far parking box above the hive. `AUTON_PARK_DEADLINE` records the interrupted stage/time/count, and `FLOWER_RAISED_AFTER_CLEARANCE` records measured clearance. This is an attempt to park with three seconds remaining, not a guarantee that a robot at the garden can traverse the field in that time or escape a physical obstruction.

`scripts/export_pp_2026.py` generates five complete nominal variants. `followFromCurrent` supplies the nominal chain explicitly for export; runtime early-full and deadline routes depend on the actual pose and are not represented as fixed `.pp` variants. Keep geometry edits in the pose/path block. Runtime helpers reanchor normal parking controls and use the shared garden corridor/loop controls.

`FarPartnerTurretAuto2026Test` checks actual Pedro paths, start offset, joins, turret reach at all shooting poses, garden geometry, actual-pose exits, normal parking geometry, and command cancellation across all stages. `test_far_partner_turret_routes` checks nominal branch order and four/two volley counts. Field testing is still required for the new flower shot, transit, clearance distances, and parking routes.

The Dec 4 visualizer update changes `throughHive` to a piecewise heading: 90° to 290° by progress 0.1673, tangent until 0.9674, then 270°. The actual-pose garden departure uses this same interpolator. `farParkingFromClose` now uses a linear 250° to 0° heading throughout; 360° in its endpoint declaration is equivalent to 0°. Other strategy/retry paths remain in the source even when omitted from a pasted FinalCloseShot variant.

## Optional Limelight wait

`waitForHiveUpOrPartnerTimeout()` is available but not called by the active sequence. The replacement comment is next to the opening `WaitUntil(() -> secondsSinceStart() >= firstShotDelaySeconds)`. Replace that one timer line with `waitForHiveUpOrPartnerTimeout(),` to opt in. It uses the FAR face, the existing delay measured from Play, and 0.30 seconds of confirmed-UP settling. Settings are `USE_HIVE_VISION_WAIT` and `HIVE_UP_SETTLE_SECONDS`. The existing startup readiness and turret alignment gates still apply. The 27-second parking override also interrupts the optional wait. See [the shared hive wait guide](HiveUpWait2026.md).

The far-flower approach already has `.endAfter(2.5)`. The unbounded near-flower approach retains its `// TODO: Add a timeout...` comment.

## Per-volley fixed RPMs

Fixed RPMs now live in this opmode as independent per-volley values. See [the per-shot RPM guide](AutonomousShooterRpm2026.md) for parameter names and map/regression precedence. Changing one volley does not change another or a different autonomous opmode.
