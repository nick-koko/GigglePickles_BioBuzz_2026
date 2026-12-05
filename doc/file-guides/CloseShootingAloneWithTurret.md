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

`waitForFarHiveTipOrTimeout()` is active immediately after the second FAR volley. Manual mode still skips the check and preserves the D-pad choice. In vision mode:

- Normal completion callbacks total the latched starting ball counts for the garden and far-flower volleys only. Preloads and the final volley are excluded. A cancelled feed contributes nothing. Each volley contributes at most four. This is a counted load sent through a completed feed, not proof of exits or scoring.
- If that total is below eight, choose FAR immediately after the trailing feed completes. Do not start a camera observation timer. `LAST_SHOT_ROUTE` records `source=BALL_COUNT`, the total and `INSUFFICIENT_FAR_BALLS`.
- With eight counted balls, the timeout is measured from the completion of the second FAR feed. `LAST_SHOT_HIVE_MIN_UP_SECONDS` defaults to **1.0 s**; `LAST_SHOT_HIVE_TIP_TIMEOUT_SECONDS` remains the team's tuned **3.25 s** total timeout. Init rejects a minimum larger than the timeout.
- A fresh confirmed FAR-face UP must be observed at the stationary shooting position during this decision. No previous driving or historical observation arms it.
- An UP-to-DOWN or fresh no-tag UNKNOWN transition can select CLOSE only if tag loss begins at/after the minimum UP time and lasts `HiveVisionSubsystem2026.DOWN_CONFIRM_SECONDS` (default 0.25 s). Reacquiring UP resets that loss timer. Loss before the minimum invalidates the UP baseline; waiting longer cannot turn an early disappearance into a valid tip.
- Stale/frozen frames, wrong pipeline, wrong face/alliance, and unusable camera evidence invalidate the baseline and cannot count as a tip. The camera adapter distinguishes those conditions (`UNAVAILABLE`) from fresh images without tags (`UNKNOWN`). A visible tag still awaiting UP confirmation is not tag-loss evidence.
- No qualifying transition by the deadline chooses FAR, including DOWN without a preceding qualified UP. A qualifying debounced transition exactly at the deadline can choose CLOSE.

The chassis stays at the far shooting spot during the check. The helper asserts a clear stationary hive view only during observation, and clears it on completion or interruption. Once selected, the final route remains latched through near-flower collection. `HiveTipDecision2026` is the pure clock/decision helper; it does not drive, shoot, or query hardware. It is separate from `HiveUpWait2026`, which waits for UP to authorize a partner shot. Normal vision state reporting and partner waits keep their existing behavior.

`FAR_VOLLEY_COUNT`, `LAST_SHOT_HIVE_DECISION_START`, `LAST_SHOT_ROUTE`, and cancellation events record the counted loads, decision timing, minimum UP period, UP baseline and missing-tag duration. Init and runtime telemetry show the mode, counts, timeout and selected route.

The FAR final route reverses the existing far-to-near corridor (its two control points in reverse order) from the near flower to the existing far shooting location at heading 117 degrees, then uses `parkingFromFar()`. The CLOSE final route and its parking path remain unchanged. These choices use `IfElseCommand` evaluated at runtime; do not replace them with Java ternaries constructed before the vision decision.

## Checks and exports

`AloneTurretLastShot2026Test` covers fake-clock UP/DOWN/UNKNOWN decisions, cancellation, Init controls, path joins, turret reach, and full sequence placement. `test_turret_helper_commands_export_both_flowers_and_all_four_shots` verifies both final routes with and without the garden retry. The visualizer has separate LastShotFar/LastShotClose variants; the vision-dependent wait is runtime behavior, not a fixed `.pp` delay. Keep only NoGardenRetry exports in `pedro_paths` per the current competition workflow.

## Per-volley fixed RPMs

Fixed RPMs now live in this opmode as independent per-volley values. See [the per-shot RPM guide](AutonomousShooterRpm2026.md) for parameter names and map/regression precedence. Changing one volley does not change another or a different autonomous opmode.
