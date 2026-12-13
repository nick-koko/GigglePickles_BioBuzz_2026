# CloseWithPartnerShootingOnlyOnceWithTurret

Owner: BioBuzz autonomous/pathing and vision.

Setup telemetry is written directly in `onWaitForStart()`: D-pad role and, for the FAR shoot-once role, the parking choice, then alliance, the team's HTML greeting/color and Plan, separated by blank lines. Diagnostics follow. Running telemetry shows diagnostics without repeating the setup greeting/options. There is no Y option; controls, paths and logging are unchanged.

Source: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/CloseWithPartnerShootingOnlyOnceWithTurret.java`.
Driver Station: **Start Close Partner Shoots Once With Turret**, Autonomous / Comp.

A separate copy of Close Alone With Turret. Default role: our partner shoots one FAR second-tip volley and parks. D-pad Up selects the alternate role where WE shoot once from FAR and park. The supplied December 8 visualizer section is kept together, using Pedro 2 compatibility shims. The base opmode is unchanged.

## Init role and parking controls

- D-pad Up: **We are the Partner Shooting Only Once**. Start `(62.5,132,90 degrees)`, matching Far With Partner With Turret. Shoot one preload volley without driving first, then take the direct parking line to `(13,119,0 degrees)`, also matching Far With Partner.
- D-pad Down: return to the default Close route described below.
- While the FAR shoot-once role is selected, D-pad Left chooses immediate parking (default). D-pad Right waits until `FAR_PARTNER_PARK_AT_SECONDS=20.0` seconds **after Play** before beginning parking. This is not 20 seconds after the shot. If the shot finishes later, parking is allowed immediately. The flywheel and all feed motors stop after feed completion while waiting.
- Mode changes set the corresponding starting pose once during Init and reset opening-RPM/startup selection; holding a D-pad direction does not repeatedly reset odometry. Role/parking inputs are not processed after Play. X=Blue/B=Red remains unchanged.
- FAR opening retains Far With Partner's vision-first `Face.FAR` UP wait and Play-relative timer fallback: `FAR_PARTNER_USE_HIVE_VISION_WAIT=true`, `FAR_PARTNER_FIRST_SHOT_DELAY_SECONDS=10.0`, `FAR_PARTNER_HIVE_UP_SETTLE_SECONDS=0.10`. Left/Right selects parking, not this shot timer. `FAR_PARTNER_PRELOAD_RPM=2945` is independent of Close preloads. Startup/turret readiness and feed-relative departure remain active. There are no pickups or additional volleys in this role.
- `PARTNER_ONCE_PLAN` records the selected role/parking choice. `FAR_PARTNER_PARK_WAIT` records the absolute park deadline; the shared hive helper logs FAR wait start/end/cancellation. Timing settings are validated at Init; the park time is captured at Play. The default Close route keeps its mandatory NEAR check.

## Default Close sequence

1. Shoot preloads at `(54.178,8.75,270 degrees)`.
2. Collect the garden and shoot at FAR `(35,120,117 degrees)` to help finish the second tip.
3. Collect Far flower `(46.22,128.8,90 degrees)` and return directly to CLOSE `(42.92,14.34,250 degrees)`. There is no additional Far-flower shot at FAR.
4. Check fresh confirmed NEAR UP within `CLOSE_HIVE_MAX_WAIT_SECONDS=4.0`, requiring `CLOSE_HIVE_UP_SETTLE_SECONDS=0.10`. Fresh continuous approach evidence can satisfy confirmation immediately. If UP is currently confirmed with a streak beginning by the deadline, allow only the remainder of that same 100ms confirmation period (maximum total policy window 4.1 seconds). Losing confirmation, including a changed streak timestamp between command polls, immediately selects FAR during grace. No tags, stale/wrong-face/wrong-alliance readings or first UP confirmation after the deadline cannot authorize CLOSE or earn grace. The underlying two-distinct-frame confirmation is unchanged.
5. UP: shoot this load at CLOSE, collect near flower `(13,45.63,180 degrees)`, return to `(42.924,14.3419,250 degrees)`, shoot again without another hive check, then follow the pasted parking curve to `(13,95.3931,0 degrees)`.
6. Otherwise: select `SHOT_3_FAR_FALLBACK_RPM`, cross the established X=35 corridor back to FAR, shoot this load and park directly. Skip the entire near-flower pickup and fourth volley.

The hive decision is mandatory for this strategy; there is no inherited manual final-shot/Limelight-disable selection. X=Blue/B=Red during Init. Limelight mapping still fails visibly at Init for missing required hardware. Use the current camera pipeline configuration. See [the shared hive guide](HiveUpWait2026.md).

## Preserved behavior and tuning

All six fixed RPMs are opmode-owned. FAR shoot-once preload is 2945. Default Close role: preload 2985, garden/FAR 2945, third/CLOSE 2933, third/FAR fallback 2945, fourth/CLOSE 2933. These are copied from the current Close Alone settings for the corresponding shooting locations, not newly measured values. Map/regression flags and first-volley override retain the same selection priority. Tune each field independently.

Retains shared shooter startup readiness, turret alignment/timeout, early autonomous gate opening, 0.5-second feed-relative departure per volley, delayed 0.5-second flower raise on departure, full-load collection interruption, garden timeout/retry, stage LEDs, logging and validated autonomous-to-TeleOp handoff. No default motor/controller/boost settings are changed. Far-flower approach retains a 2.5-second timeout. Near-flower approach retains the base's timeout TODO. As with Close Alone, no global forced-parking deadline is introduced by this copy.

`PARTNER_ONCE_CLOSE_HIVE_CHECK_START`, `PARTNER_ONCE_SHOT_ROUTE`, and cancellation events identify the check, observation and chosen branch. `thirdTipHiveReady()` reads the actual wait result at runtime; undercounts do not bypass the vision check. Separate fallback/retry geometry is below the contiguous pasteable normal-path section.

## Validation and exports

`PartnerOnceTurretAuto2026Test` checks path joins, pasted geometry/headings, turret reach at shot locations, actual UP/DOWN/stale/wrong-face decision adapter, cancellation, branch path order and per-shot RPM selection. `test_partner_once_auto_2026.py` checks visualizer exports for normal and fallback branches, including garden retry variants. Competition review files retain the two Close NoGardenRetry variants and the two FAR shoot-once parking choices. Static `.pp` timing omits the runtime hive/absolute-clock waits; both FAR exports have the same geometry. The full route and timing need robot verification.

The test suite also checks D-pad selection and one-time pose updates, parity with the current Far start/parking coordinates, one-volley-only branches, and the absolute 20-second park clock.

The Close decision uses `startSnapshotCheckWithUpGrace`; the other active turret autos now use the same confirmation/grace policy, with their original clock anchors. Logs include `up_grace` and `grace_deadline_s`. The focused fake-clock tests reproduce the December 8 18:56 rejection under the old 300ms policy and acceptance with the new 100ms policy.

The FAR shoot-once opening now calls `waitForUpOrTimeoutWithUpGrace`: 100ms confirmation, original Play-relative timer, only the same UP streak present by the deadline allowed to finish. Lost/stale/wrong-face evidence or a changed streak timestamp ends grace immediately. Timer-only mode never grants vision grace.

Shot-to-departure delay is now 0.75 seconds from actual feed start at every shot call site in this opmode, including fallback shots. Each call retains its explicit value for per-shot adjustment. Feeding continues for its separately configured duration. This change adds 0.25 seconds per departure compared with the previous 0.5-second setting.

FAR help shots after a CLOSE timeout now use `AutonomousShotCoordinator2026.farHelpShot`. At the FAR shooting pose, confirmed current UP permits feeding; fresh frames without tags wait up to `FAR_HELP_MAX_WAIT_SECONDS=1.0`, then skip feeding and park with inventory retained. Unavailable/stale/frozen vision retains the shoot-anyway exception. Shot requests at or after `FAR_HELP_LATEST_SHOT_SECONDS=27.0` since Play are skipped even with UP or unavailable vision. Existing global park deadlines may interrupt sooner. The decision is rechecked during turret readiness, before the shot request; feed-relative departure timing resumes normally after a request. These configurable settings live in AutonomousShotCoordinator2026. `FAR_HELP_SHOT_DECISION` logs WAIT, SHOOT_UP, SHOOT_UNAVAILABLE or PARK.
