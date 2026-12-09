# CloseShootingAloneWithTurret

Owner: BioBuzz autonomous/pathing and vision.

Sources under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`: `pedroPathing/CloseShootingAloneWithTurret.java` and the shared `util/HiveUpWait2026.java`.

Driver Station: **Start Close Alone With Turret**, Autonomous / Comp.

Setup telemetry is written directly in `onWaitForStart()` so students can edit the lines there: Three Tip selection, blank line, alliance, blank line, team greeting/color, blank line, Plan, blank line, then diagnostics. RPM diagnostics are queued before `telemetry.update()` so they cannot appear above the choices on the next loop. Running telemetry shows diagnostics without repeating the setup greeting/options. Controls and logging are unchanged.

The sequence is close preloads, garden pickup, first FAR volley, far-flower pickup, second FAR volley (volley 3 overall), near-flower pickup, selected final volley, park. Existing RPM flags, motor powers, tuned coordinates, collection timeouts, and feed-relative departure delays are preserved.

## Init controls

- Limelight decisions default ON (`DEFAULT_USE_LIMELIGHT=true`). D-pad Left disables them; Right enables them.
- Switching OFF resets `shootLastBallsFromFar=true`. While OFF, D-pad Up selects FAR and Down selects CLOSE. Holding Left after choosing Close does not reset it every loop. Up/Down have no effect while vision is ON.
- X=Blue and B=Red remain the alliance controls. Disabling vision decisions does not remove normal Limelight hardware mapping or state telemetry.
- Y toggles **Three Tip Alone** on each press. It defaults OFF at Init, independently of the unchanged D-pad and alliance choices. Init telemetry and `AUTON_PLAN`/periodic logs record this selection.

## Three Tip Alone

`threeTipAutonomousSequence()` retains the opening CLOSE and garden/FAR volleys. It shoots volley 3 at the Far-flower pickup `(46.22,128.8,90 degrees)`, with the flower mechanism down. The approach timeout (2.5s), delayed lowering (0.2s), collection wait, and 0.5s feed-relative departure match Far With Partner's stationary Far-flower shot. Its independent `THREE_TIP_SHOT_3_FAR_FLOWER_RPM=2923` starts from that opmode's current target; the standard route still uses `SHOT_3_FAR_RPM` at its separate FAR shooting location. Map/regression priority and continuous field-target aiming are unchanged.

The pasted `threeTipFlowerNearFromFar()` goes directly from that flower to the near flower `(12.5,48.5,180 degrees)`, skipping the standard return-to-FAR shot path. Its CLOSE return and manual FAR return start at that same point; the standard mode retains its Y=50 pickup and returns. The flower mechanism raises 0.5s after departure and lowers again within 30 inches of the near flower, in that order. Normal collection interrupts immediately at four counted balls. The existing volley-4 vision/manual CLOSE/FAR decision still applies.

- If volley 4 shoots FAR (including manual FAR selection), park from FAR and skip the extra pickup.
- If volley 4 shoots CLOSE, follow `farPartnerPickup()` to `(10,110,90 degrees)`, collect, return via `closeShootingFromPartnerPickup()` to `(42.92,14.34,250 degrees)`, shoot volley 5 using independent `THREE_TIP_SHOT_5_CLOSE_RPM=2933`, then use `threeTipParking()` to the existing park destination. The partner approach holds 270 degrees from t=0.1602 to 0.4648, turns to 90 by t=0.6408, then holds 90. No additional hive wait is inserted after a successful CLOSE volley.
- Partner pickup uses the normal intake/counting subsystem and `collectUntilFull`, with a 4.5s approach timeout and up to 1.0s collection wait. `PARTNER_PICKUP_SLOW_START=0.75` is **distance completion**, with `PARTNER_PICKUP_SLOW_POWER=0.40`, like the garden approach. These four parameters are independently adjustable. The next path restores the follower's normal configured power.
- An early full-count exit cancels the pickup and any remaining wait. Runtime return geometry starts at the actual pose and heading, so it does not first try to reach the nominal pickup endpoint or jump to a nominal 90-degree heading. The `.pp` review shows the full nominal pickup/return.

All new geometry is separate from the standard path definitions. The new route and its total match time require robot testing; no new global parking deadline was added. `ThreeTipAlone2026Test` exercises all vision/manual and CLOSE/FAR command trees, distinct volley RPM selection, Y press/hold behavior, path joins, slowdown and early-full departure. `test_three_tip_alone_2026.py` checks all 16 route variants and the pasted points/headings. NoGardenRetry `.pp` exports include separate ThreeTipAlone CLOSE and FAR-fallback plans.

## Final-volley decision at CLOSE

With vision ON, there is no hive wait at FAR after volley 3. Collect the near flower, then always follow `closeShootingFromFlower()` to `(42.924,14.3419,250 degrees)` with the final CLOSE RPM selected. At arrival, `waitForCloseHiveUpOrTimeout()` checks fresh confirmed `Face.NEAR` UP:

- `LAST_SHOT_CLOSE_HIVE_MAX_WAIT_SECONDS=0.5` is the search window at CLOSE; a confirmed UP streak present at its deadline may finish its remaining 100ms confirmation.
- `LAST_SHOT_CLOSE_HIVE_UP_SETTLE_SECONDS=0.10` requires continuous confirmed UP; fresh continuous approach evidence can satisfy this immediately on arrival. This uses the same alliance-filtered two-frame camera confirmation as normal vision.
- UP settled within the window selects a CLOSE final volley, followed by `parking()`.
- DOWN, no tags, stale/frozen frames, wrong face/alliance/pipeline, or UP that cannot finish the same permitted confirmation streak selects FAR. No missing-tag observation is called proof of a tip.
- The FAR fallback first selects `SHOT_4_FAR_RPM`, then follows `closeToFarShooting()` from CLOSE to `(35,120,117 degrees)`, shoots, and uses `parkingFromFar()`. The cubic controls `(35,20)` and `(35,85)` reuse the established left-side hive corridor; the field route needs testing.

`HiveUpWait2026.startSnapshotCheckWithUpGrace` accepts settled approach evidence immediately. At timeout it grants only the remaining confirmation time of the current UP streak, capped at 100ms extra. Losing confirmation or receiving a changed UP-streak timestamp during grace selects FAR immediately. First UP confirmation after the deadline earns no grace. Old historical UP cannot qualify because the camera adapter checks freshness, alliance and physical face.

The old `waitForFarHiveTipOrTimeout`, its five-second wait, minimum-UP timer and eight-ball bypass are removed from the active opmode. FAR load totals remain logged as diagnostics, but do not override positive UP evidence: field testing demonstrated undercounts. `FAR_VOLLEY_COUNT`, `LAST_SHOT_CLOSE_HIVE_CHECK_START`, `LAST_SHOT_ROUTE`, and cancellation events describe the count, observation, result and selected route.

With vision OFF, D-pad up/down retains the old manual choice. FAR goes directly from the near flower to FAR via `farShootingFromNearFlower()`; CLOSE goes directly to CLOSE. Neither manual choice performs the camera check or the CLOSE-to-FAR detour. Mode is selected during Init; the later vision result and parking choice are evaluated at runtime.

## Checks and exports

`AloneTurretLastShot2026Test` checks route joins, corridor clearance, turret reach, Init selections, current-face/freshness rules and late-bound routing. It also retains the legacy pure FAR-transition policy checks for `HiveTipDecision2026`, which is no longer used by this opmode. `HiveUpWait2026Test` covers the active bounded same-streak UP grace alongside retained legacy hard-deadline APIs.

`test_turret_helper_commands_export_both_flowers_and_all_four_shots` checks both vision and manual command trees. CLI exports show the default vision plan: LastShotClose visits CLOSE and parks; LastShotFar visits CLOSE, takes the new corridor to FAR, shoots there and parks. Keep only NoGardenRetry exports in `pedro_paths` per the competition workflow. The camera wait is runtime behavior and is omitted from fixed visualizer timing.

## Per-volley fixed RPMs

Fixed RPMs now live in this opmode as independent per-volley values. See [the per-shot RPM guide](AutonomousShooterRpm2026.md) for parameter names and map/regression precedence. Changing one volley does not change another or a different autonomous opmode.

## Shot-start scheduling and early gate opening

All three competition turret autos use `AutonomousShotCoordinator2026` to evaluate turret readiness and request the shot in the same command update. This removes the old nested readiness/logging/shot-start command steps. Per-shot departure delays remain measured from actual feed start, and feeding/boost/completion continue independently after departure.

The gate opens during autonomous Init, with all three feed motors stopped. At later shooting locations, gate preparation overlaps hive checks, existing `settleBeforeShot(...)` pauses, and turret aiming once the chassis is effectively stopped. Defaults in `AutonomousShotCoordinator2026` are translation <=2 in/s and rotation <=10 deg/s. Driving, collection, parking, invalid velocity, resumed movement before feeding, cancellation and Stop clear early preparation. Preparation never starts the flywheel, feeding, boost, or a volley. Actual shot permission still uses the existing turret/readiness/hive rules; these speed limits govern early opening only.

`ShotSequenceController2026` preserves the first actual gate-open command timestamp across idle preparation and shot start. The usual 0.10-second gate delay only waits for time that has not already elapsed. Without an earlier command, the normal full gate wait remains. Logs include `AUTON_GATE_PREOPEN`, inactive phase `AUTON_GATE_PREOPEN`, and the existing actual gate/feed timestamps. The coordinator's config is captured in the autonomous logs. Its Init and arrival preopen flags can independently disable early opening. Normal TeleOp and shot-test gate behavior are unchanged.

Turret ready tolerance is an angle, not a fixed time: `TurretSubsystem2026.READY_TOLERANCE_DEGREES`, speed <=15 deg/s, and three consecutive ready loops. The existing per-opmode 0.75-second aim timeout remains. TeleOp instead uses its own 8-degree starting-shot error limit plus chassis motion checks. Consult current source for live/default tolerance changes.
