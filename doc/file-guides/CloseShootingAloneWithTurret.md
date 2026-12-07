# CloseShootingAloneWithTurret

Owner: BioBuzz autonomous/pathing and vision.

Sources under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`: `pedroPathing/CloseShootingAloneWithTurret.java` and the shared `util/HiveUpWait2026.java`.

Driver Station: **Start Close Alone With Turret**, Autonomous / Comp.

The sequence is close preloads, garden pickup, first FAR volley, far-flower pickup, second FAR volley (volley 3 overall), near-flower pickup, selected final volley, park. Existing RPM flags, motor powers, tuned coordinates, collection timeouts, and feed-relative departure delays are preserved.

## Init controls

- Limelight decisions default ON (`DEFAULT_USE_LIMELIGHT=true`). D-pad Left disables them; Right enables them.
- Switching OFF resets `shootLastBallsFromFar=true`. While OFF, D-pad Up selects FAR and Down selects CLOSE. Holding Left after choosing Close does not reset it every loop. Up/Down have no effect while vision is ON.
- X=Blue and B=Red remain the alliance controls. Disabling vision decisions does not remove normal Limelight hardware mapping or state telemetry.

## Final-volley decision at CLOSE

With vision ON, there is no hive wait at FAR after volley 3. Collect the near flower, then always follow `closeShootingFromFlower()` to `(42.924,14.3419,250 degrees)` with the final CLOSE RPM selected. At arrival, `waitForCloseHiveUpOrTimeout()` checks fresh confirmed `Face.NEAR` UP:

- `LAST_SHOT_CLOSE_HIVE_MAX_WAIT_SECONDS=0.5` is the maximum observation time at CLOSE.
- `LAST_SHOT_CLOSE_HIVE_UP_SETTLE_SECONDS=0.30` requires continuous confirmed UP; fresh continuous approach evidence can satisfy this immediately on arrival. This uses the same alliance-filtered two-frame camera confirmation as normal vision.
- UP settled within the window selects a CLOSE final volley, followed by `parking()`.
- DOWN, no tags, stale/frozen frames, wrong face/alliance/pipeline, or UP that has not settled by the deadline selects FAR. No missing-tag observation is called proof of a tip.
- The FAR fallback first selects `SHOT_4_FAR_RPM`, then follows `closeToFarShooting()` from CLOSE to `(35,120,117 degrees)`, shoots, and uses `parkingFromFar()`. The cubic controls `(35,20)` and `(35,85)` reuse the established left-side hive corridor; the field route needs testing.

`HiveUpWait2026.startSnapshotCheck` supplies a hard deadline with no late-tip settling grace. Existing partner waits keep their original reference clocks and late-UP grace behavior. Fresh settled UP that qualified before the deadline can still be accepted by the next normal control-loop update. Old historical UP cannot qualify because the camera adapter checks freshness, alliance and physical face.

The old `waitForFarHiveTipOrTimeout`, its five-second wait, minimum-UP timer and eight-ball bypass are removed from the active opmode. FAR load totals remain logged as diagnostics, but do not override positive UP evidence: field testing demonstrated undercounts. `FAR_VOLLEY_COUNT`, `LAST_SHOT_CLOSE_HIVE_CHECK_START`, `LAST_SHOT_ROUTE`, and cancellation events describe the count, observation, result and selected route.

With vision OFF, D-pad up/down retains the old manual choice. FAR goes directly from the near flower to FAR via `farShootingFromNearFlower()`; CLOSE goes directly to CLOSE. Neither manual choice performs the camera check or the CLOSE-to-FAR detour. Mode is selected during Init; the later vision result and parking choice are evaluated at runtime.

## Checks and exports

`AloneTurretLastShot2026Test` checks route joins, corridor clearance, turret reach, Init selections, current-face/freshness rules and late-bound routing. It also retains the legacy pure FAR-transition policy checks for `HiveTipDecision2026`, which is no longer used by this opmode. `HiveUpWait2026Test` covers hard CLOSE deadlines alongside unchanged partner settling/grace behavior.

`test_turret_helper_commands_export_both_flowers_and_all_four_shots` checks both vision and manual command trees. CLI exports show the default vision plan: LastShotClose visits CLOSE and parks; LastShotFar visits CLOSE, takes the new corridor to FAR, shoots there and parks. Keep only NoGardenRetry exports in `pedro_paths` per the competition workflow. The camera wait is runtime behavior and is omitted from fixed visualizer timing.

## Per-volley fixed RPMs

Fixed RPMs now live in this opmode as independent per-volley values. See [the per-shot RPM guide](AutonomousShooterRpm2026.md) for parameter names and map/regression precedence. Changing one volley does not change another or a different autonomous opmode.
