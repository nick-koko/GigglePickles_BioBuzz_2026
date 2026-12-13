# FastTippingWithPartnerTryFor4

Owner: BioBuzz autonomous/pathing and vision.

Source: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/FastTippingWithPartnerTryFor4.java`.
Driver Station: **fastTippingWithPartnerTryFor4**, Autonomous / Comp.

This is a separate opmode; existing autos are unchanged. Required robot/turret/Limelight mapping, continuous turret aiming, startup RPM readiness, asynchronous feed/departure, early gate preparation, logging, validated pose handoff, and Init LED indicators follow the current competition autos. Telemetry stays directly in `onWaitForStart()` for students to edit.

## Init controls

- D-pad Down (default): **1st Tip / Close**. Start `(54.178,8.75,270 degrees)`.
- D-pad Up: **2nd Tip / Far**. Start `(62.5,132,90 degrees)`.
- Close start defaults to **partner rescues tip 2**. D-pad Left selects **we rescue** after the local four-second timeout; Right selects **partner rescues**, waiting for CLOSE UP until the parking deadline. The choice appears directly below the role in Init telemetry and in `FAST_TIP_PLAN`. It is ignored for Far start.
- X=Blue, B=Red. These select alliance/vision/LED color; the paths retain the existing field-coordinate convention.

Changing role resets the starting pose and initial RPM selection once; holding a button does not repeatedly reset odometry. There is no Y or manual help/trust option in this auto.

## Close-start route

1. Stationary Close preloads.
2. Garden collection with the existing slow approach, timeout, retry, and immediate four-ball exit; shoot at `(35,120,117 degrees)`.
3. Collect near flower `(13,50,180 degrees)` and return to Close `(42.924,14.3419,250 degrees)`.
4. By default, wait for current NEAR UP until the Play-relative parking deadline (27s); if it never appears, park directly from the actual CLOSE pose without a help volley. With **we rescue** selected, check current NEAR UP for up to `CLOSE_HIVE_CHECK_SECONDS=4.0`, confirmed for `HIVE_UP_SETTLE_SECONDS=0.10`. Fresh approach evidence counts. If not confirmed, return to the main Far spot, shoot that load, then park immediately; skip random pickup.
5. If UP, shoot Close, turn for the random pickup sweep, collect, and return to the main Far shooting spot. In the default partner-rescue mode, check FAR UP for up to `RANDOM_FAR_HIVE_CHECK_SECONDS=8.0`, releasing early on confirmed UP. UP shoots FAR and parks. Otherwise, default `ENABLE_THIRD_TIP_RESCUE=false` parks directly from FAR, retaining inventory. Setting that source/config flag true allows a positive tracked ball count to take `randomFarToCloseRescue()` to CLOSE for a third-tip rescue, then `closeWaitParking()` to park at `(13,119,0 degrees)`. Zero count parks directly from FAR. The explicit **we rescue tip 2** option retains the original deadline-based final FAR wait.

The explicit turns bridge the pasted tangent path's heading discontinuities (250 to the initial travel tangent; final tangent about 34.76 to the next path's 90). Each holds X/Y with Pedro and has adjustable tolerance/timeout. The opportunistic last feed requires positive current FAR UP, but has no ball-count gate: undercounts must not silently discard collected balls.

## Far-start route

1. Spin up at Start and wait for positive current FAR UP. `FAR_OPENING_UP_MAX_SECONDS=10.0` is measured from Play. If no UP by that limit, park from Start without shooting. This is deliberately a wait-for-UP/park policy, rather than the older auto's timer-fallback shot.
2. Shoot preloads, collect the Far flower, then depart directly through the pasted hive corridor to the new Close spot `(61.1702,14.5853,273 degrees)`. Do not shoot at the Far flower. Raise the flower mechanism 0.5s after departure.
3. Wait for positive current NEAR UP until `FAR_CLOSE_UP_DEADLINE_SECONDS=22.0` **after Play**, not 22 seconds after arrival. If not confirmed, return through the hive corridor and park on the Far side without feeding that load; there is no help volley.
4. If UP, shoot Close, follow the pasted random-pickup path, move to `(56.9808,125.4761,90 degrees)`, wait for current FAR UP, shoot and park `(13,119,0 degrees)`. If FAR UP is not confirmed before the parking deadline, skip this last shot and park.

The opening FAR and subsequent CLOSE waits use the existing fresh two-frame/100ms confirmation and bounded same-streak UP grace. Stale/UNKNOWN/wrong-face results cannot authorize shooting. Timeout return geometry reuses the supplied through-hive controls in reverse, followed by the pasted Far parking curve.

Far start and the Close-start **we rescue tip 2** option share `shootRandomPickupWhenFarUp()` for their final random-pickup load. Its separate `randomHiveWait` uses the same current-frame/100ms policy, labeled `FAST_RANDOM_FAR` in `HIVE_WAIT_START` / `HIVE_WAIT_END` logs. Its deadline is `AUTON_DURATION_SECONDS - PARK_TIME_REMAINING_SECONDS` since Play (currently 27s). The global parking deadline takes priority over any confirmation grace, cancels the wait/shot, and parks from actual pose. A timed-out result never starts feeding. Runtime telemetry shows the final wait result.

## Independent fixed RPMs

| Setting | RPM | Location / load |
| --- | ---: | --- |
| `CLOSE_SHOT_1_PRELOAD_RPM` | 2985 | Close Start |
| `CLOSE_SHOT_2_FAR_RPM` | 2945 | Garden balls, main Far |
| `CLOSE_SHOT_3_CLOSE_RPM` | 2933 | Near-flower balls, Close |
| `CLOSE_SHOT_3_FAR_FALLBACK_RPM` | 2945 | Same load, help Far then park |
| `CLOSE_SHOT_4_RANDOM_FAR_RPM` | 2945 | Random load, main Far |
| `FAR_SHOT_1_PRELOAD_RPM` | 2945 | Far Start |
| `FAR_SHOT_2_CLOSE_RPM` | 2907 | New Close spot; regression estimate |
| `FAR_SHOT_3_RANDOM_FAR_RPM` | 2844 | New Far spot; regression estimate |

The two estimates were calculated using the current TeleOp regression (2907.320 and 2844.087 RPM), then rounded into independent fixed literals. They require shot tuning. Regression/map default OFF; enabling their flags uses the shared selector's established priority and full-volley holds. Later regression edits do not alter these fixed estimates automatically.

## Timing, pickup and parking

`SHOT_DEPARTURE_SECONDS=0.75` remains measured from feed start; full feed completion continues independently during departure. `FLOWER_RAISE_DELAY_SECONDS=0.5` runs in parallel with departure. Both flower approaches have a 2.5s limit. Random sweeps have a 4.5s limit and use ordinary intake capacity control: collecting four stops the feed motors, while the chassis completes its corridor instead of cutting directly across the field. Timed-out sweep departures reanchor the shooting approach to actual position.

All stages are wrapped by a parking deadline at `AUTON_DURATION_SECONDS - PARK_TIME_REMAINING_SECONDS` (30 - 3 = 27s after Play). It cancels pending shots, turns, waits, delayed servo commands and old following before parking from actual pose. It does not restart an existing park. Right-side early exits go above the hive before crossing left; left-side exits stay on the left. Three seconds is a configurable reserve, not a guarantee from every field position. Match duration and random pickup success need robot testing.

## Checks and exports

`FastTipping2026Test` checks actual command-tree path/RPM selection for every camera result branch, Init role/pose selection, current-face camera gates (including final random shots for both starts), no final feeding on DOWN/stale/wrong-face/missing evidence or timeout, wait cancellation, the Play-relative 22s cutoff, explicit turns, finite geometry, turret reach and deadline cancellation order. `test_fast_tipping_2026.py` checks all eighteen export branches, pasted points/headings, shot counts and path joins. Keep only the five nominal review variants without GardenRetry; final no-UP variants use the same geometry with the last shot skipped. `.pp` files show nominal complete routes; camera/startup/aim/turn waits, early collection exits and forced parking are runtime behavior.

FAR help shots after a CLOSE timeout now use `AutonomousShotCoordinator2026.farHelpShot`. At the FAR shooting pose, confirmed current UP permits feeding; fresh frames without tags wait up to `FAR_HELP_MAX_WAIT_SECONDS=1.0`, then skip feeding and park with inventory retained. Unavailable/stale/frozen vision retains the shoot-anyway exception. Shot requests at or after `FAR_HELP_LATEST_SHOT_SECONDS=27.0` since Play are skipped even with UP or unavailable vision. Existing global park deadlines may interrupt sooner. The decision is rechecked during turret readiness, before the shot request; feed-relative departure timing resumes normally after a request. These configurable settings live in AutonomousShotCoordinator2026. `FAR_HELP_SHOT_DECISION` logs WAIT, SHOOT_UP, SHOOT_UNAVAILABLE or PARK.


## Random-load third-tip rescue

The default Close-start partner-rescue mode uses a bounded FAR check, then parks if UP is not confirmed. `ENABLE_THIRD_TIP_RESCUE=false` is the default; there is no additional Init button choice. Enable it in source/config only when a fast partner leaves enough time to cross back. `RANDOM_FAR_HIVE_CHECK_SECONDS` is adjustable in Panels or source; it is a maximum with early UP release. Larger values consume rescue travel time. The global parking deadline remains authoritative.

`randomFarToCloseRescue()` initially follows the X=35 corridor from `(35,120,117 degrees)`, controls `(35,85)` and `(35,20)`, to the existing CLOSE point `(42.924,14.3419,250 degrees)`. Runtime geometry is reanchored after the random approach. The independently adjustable fixed target is `CLOSE_SHOT_4_RESCUE_CLOSE_RPM=2933`. Map/regression selection follows normal rules. `nearHelpShot` checks the NEAR face at arrival using the existing help policy: confirmed UP permits, healthy no tags waits up to one second then skips, unavailable vision permits the requested fallback, and no new request starts at/after 27 seconds. `FAST_THIRD_TIP_RESCUE` records count and elapsed time.

The source points are initial geometry for field tuning. `.pp` variants ending in `RescueThirdTip` include the cross-field rescue and CLOSE-to-park path. `ParkFromFar` omits the rescue when disabled or inventory is empty. The exporter now covers 18 nominal branches, including both rescue choices and counted empty/nonempty random loads. Static previews show the successful rescue shot; camera rejection or deadline can skip it at runtime.
