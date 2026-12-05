# CloseShootingAloneWithTurret

Owner: BioBuzz autonomous/pathing and vision.

Sources under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`: `pedroPathing/CloseShootingAloneWithTurret.java` and `util/HiveTipDecision2026.java`.

Driver Station: **Start Close Alone With Turret**, Autonomous / Comp.

The sequence is close preloads, garden pickup, first FAR volley, far-flower pickup, second FAR volley (volley 3 overall), near-flower pickup, selected final volley, park. Existing RPM flags, motor powers, tuned coordinates, collection timeouts, and feed-relative departure delays are preserved.

## Init controls

- Limelight decisions default ON (`DEFAULT_USE_LIMELIGHT=true`). D-pad Left disables them; Right enables them.
- Switching OFF resets `shootLastBallsFromFar=true`. While OFF, D-pad Up selects FAR and Down selects CLOSE. Holding Left after choosing Close does not reset it every loop. Up/Down have no effect while vision is ON.
- X=Blue and B=Red remain the alliance controls. Disabling vision decisions does not remove normal Limelight hardware mapping or state telemetry.

## Post-shot decision

`waitForFarHiveTipOrTimeout()` is active immediately after the second FAR volley. It skips itself in manual mode. In vision mode it waits for the shared feed sequence to finish, then starts `LAST_SHOT_HIVE_TIP_TIMEOUT_SECONDS` (default 1.0 s). The chassis stays at the far shooting spot during this check. It asserts a clear stationary hive view only during the check and reads fresh confirmed `Face.FAR` observations.

- Confirmed DOWN before/at timeout latches CLOSE immediately.
- Still UP at timeout latches FAR to help finish tipping.
- UNKNOWN at timeout also latches FAR, as requested. Stale frames, wrong face/alliance, and camera faults cannot count as a tip.

The camera's normal `DOWN_CONFIRM_SECONDS` debounce (default 0.25 s) confirms missing tags; a one-frame absence is not a tip. No historical DOWN state authorizes this choice. Once chosen, the route stays latched while collecting the near flower. The helper clears its clear-view assertion on completion or interruption. `HiveTipDecision2026` is the pure clock/decision helper; it does not drive, shoot, or query hardware. It is separate from `HiveUpWait2026`, which waits for UP to authorize a partner shot.

`LAST_SHOT_HIVE_DECISION_START`, `LAST_SHOT_ROUTE`, and cancellation events record the decision and reason. Init and runtime telemetry show the mode, timeout and selected route.

The FAR final route reverses the existing far-to-near corridor (its two control points in reverse order) from the near flower to the existing far shooting location at heading 125 degrees, then uses `parkingFromFar()`. The CLOSE final route and its parking path remain unchanged. These choices use `IfElseCommand` evaluated at runtime; do not replace them with Java ternaries constructed before the vision decision.

## Checks and exports

`AloneTurretLastShot2026Test` covers fake-clock UP/DOWN/UNKNOWN decisions, cancellation, Init controls, path joins, turret reach, and full sequence placement. `test_turret_helper_commands_export_both_flowers_and_all_four_shots` verifies both final routes with and without the garden retry. The visualizer has separate LastShotFar/LastShotClose variants; the vision-dependent wait is runtime behavior, not a fixed `.pp` delay. Keep only NoGardenRetry exports in `pedro_paths` per the current competition workflow.

## Per-volley fixed RPMs

Fixed RPMs now live in this opmode as independent per-volley values. See [the per-shot RPM guide](AutonomousShooterRpm2026.md) for parameter names and map/regression precedence. Changing one volley does not change another or a different autonomous opmode.
