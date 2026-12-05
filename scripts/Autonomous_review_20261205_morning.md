# Morning autonomous timing and TeleOp handoff review

Source: Downloads/TodayLogs. Reviewed the three CloseShootingAloneWithTurret runs beginning082834,082934,083216, plus following TeleOps083300 and083403. Earlier overnight sessions in the folder are separate. Operator confirmed the robot remained at the third autonomous endpoint and went directly into TeleOp without restart, redeploy or interrupted/repeated Init.

## Run summary

| Run | Recorded endpoint | Outcome supported by logs |
| --- | --- | --- |
| Auto1 082834 / c4137048 |6.779s, DRIVE_TO_SHOOT | Operator-aborted first run; one volley fed. |
| Auto2 082934 / ad870a12 |30.134s, PARK | Four feed starts. Last feed starts29.170s; OpMode stop cuts its active timer at30.134s, about0.964s of the nominal1.0s feed. Operator reports shots were fine. Park begins30.045s and is not recorded complete. |
| Auto3 083216 / c98cd544 |30.095s, SHOOT | Fourth feed starts29.574s, active for about0.521s before OpMode stop. No completed final-feed or DONE event. Consistent with a30-second external cutoff; log cannot identify driver stop versus SDK timing. |
| TeleOp083300 /34b88be0 |35.167s | Flywheel enabled throughout; zero shot sequences despite126 RT-held SAMPLE rows. Every requested sample has fire_permitted=false. |
| TeleOp083403 /5e0739f5 |42.588s | Five sequences feed; one cancelled after feeding started, remaining four timed completion. Confirms a subsequent fresh run could shoot. |

## Arrival waits

Solo turret sequence has unconditional Delay(0.75) after returnFromFlower for volley3 and final volley4. Each shoot then runs waitForTurretAim (up to0.75s once canShoot is true), followed by shared gate preparation0.1s. Sequential-command and loop scheduling add observed overhead. The0.8s shoot parameter releases departure after feed starts; it is not an additional pre-shot delay.

| Run / volley | Follower first reports not busy after return | Feed starts | Gap |
| --- | ---: | ---: | ---: |
| Auto2 volley2 |8.629 |9.734 |1.105s |
| Auto2 volley3 |14.688 |16.556 |1.868s |
| Auto2 volley4 |27.322 |29.170 |1.848s |
| Auto3 volley2 |10.244 |11.251 |1.007s |
| Auto3 volley3 |16.452 |17.603 |1.151s |
| Auto3 volley4 |28.449 |29.574 |1.126s |

Follower not-busy is command completion evidence, not independent measurement of physical zero velocity. Auto2 all four aim gates logged TIMEOUT_FEED_ANYWAY. Auto3 volley2 timed out; volleys1/3/4 logged ALIGNED. This accounts for the differing delays after the fixed pause.

## Tip wait and camera evidence

Both full runs captured LAST_SHOT_HIVE_TIP_TIMEOUT_SECONDS=4.0. Auto2 observes from17.568s to21.575s; Auto3 from18.628s to22.639s. Both choose FAR with UNKNOWN_AT_TIMEOUT and TRANSPORT_STALE, rather than a fresh UP/DOWN decision. No new HIVE_STATE transition is recorded after initial UNKNOWN. This indicates stale camera transport/results, not simply an absent tag, and merits checking the Limelight live pipeline/transport. The logs do not establish a hardware or software cause for the stale feed.

Current local source already changes the timeout from4.0 to2.75, matching the user's proposed1.25-second reduction. Morning logs ran the4.0-second setting. Deploy/verify the updated configuration to get that saving. Shortening the timeout does not repair camera observations. Reducing the two unconditional0.75s return pauses could recover another1.5s while retaining conditional turret alignment and gate preparation; this is a proposed change, not applied during this review.

## Failed TeleOp shooting mechanism

Auto3 logs an AUTON_HANDOFF at30.092s: pose(34.6031,120.3206,125.4421deg), balls0, turret_reference=true, rejected_pose_samples0. The following TeleOp starts at the practice default(54.1600,8.5000,90deg), and performs CENTERING rather than restored-reference startup. At2.557s the turret becomes READY. Subsequent movement carries the logged Y into negative coordinates. RT-held poses produce nominal goal distances about151.6-162.9 inches, exceeding MAX_SHOOT_DISTANCE_INCHES=80. The flywheel is enabled and spins around3175-3214 RPM; the turret is reachable in123/126 requested samples and generally within8degrees. Incorrect pose/range is the persistent firing blocker.

The transition did not retain the intended autonomous coordinate reference. Static handoff data is normally published by AutonomousHandoff2026 and consumed by Pickles2026Teleop.onInit; the source path should select the exported pose when the flag/pose are present. The logs lack the Init input flag, saved pose, startingPose source, process identity and consumption history, so the exact reason it selected the default remains unproven. Operator ruled out deliberate repositioning, restart/redeploy and re-Init. Do not claim a specific lifecycle race or encoder failure from this evidence alone.

Inspected installed NextFTC1.1 lifecycle and Pedro extension bytecode: onInit is called once in the normal runOpMode path; Pedro constructs a new follower per Init and clears its static reference after Stop. These facts do not explain loss of GlobalRobotData on their own. Needed next: explicit snapshot input/selection logging at TeleOp Init/Play and handoff publication, and a reproducible direct auto-to-TeleOp transition test. Preserve legitimate fresh-practice mode, and do not bypass the range gate or guess a pose when handoff is absent.

## Scope

No robot code changed during this log review. Existing local edits (turret gain0.18 and hive timeout2.75) were preserved. The first priority is a reliable autonomous-to-TeleOp pose reference; the timing improvements and stale-camera investigation are separate issues.

## Turret gain comparison requested after the morning runs

Compared basic SAMPLE rows only. Eligible observations require turret READY/reachable, finite angle/velocity data, translation <=1 in/s, yaw <=3 deg/s, commanded-target rate <=3 deg/s, sample gaps <=0.25s, and these conditions continuously for0.30s. Feeding statistics select feeding=true inside that settled subset. This separates large turn/retarget transients from tracking offset. Counts are sensor samples, not independent trials.

| Run | Gain | Settled feed samples | Median absolute error | 95th percentile | Maximum |
| --- | ---: | ---: | ---: | ---: | ---: |
| 20261205_014630_565_Pickles2026Teleop_59744c4b | 0.12 | 235 | 4.083 | 6.732 | 6.860 |
| 20261205_082834_857_CloseShootingAloneWithTurret_c4137048 | 0.18 | 15 | 1.519 | 1.911 | 1.912 |
| 20261205_082934_461_CloseShootingAloneWithTurret_ad870a12 | 0.18 | 59 | 2.869 | 4.862 | 5.218 |
| 20261205_083216_532_CloseShootingAloneWithTurret_c98cd544 | 0.18 | 53 | 0.884 | 3.956 | 3.962 |
| 20261205_083403_084_Pickles2026Teleop_5e0739f5 | 0.18 | 51 | 2.608 | 4.623 | 4.684 |

Last-night video run0.12: median4.083deg,95th6.732deg,max6.860deg. Latest working TeleOp0.18: median2.608deg,95th4.623deg,max4.684deg across51 filtered feeding samples and five feed attempts. Descriptively, the new run has lower error; this is not a controlled A/B trial. Robot/turret angles, startup reference and loads differ. The only captured TurretSubsystem configuration difference between these two runs is OUTER_LOOP_KP0.12->0.18. The latest working TeleOp tests target angles approximately+77,+75,-75,-32,-80 degrees; its old problematic -20-degree region is not represented. Morning autonomous samples cover near-zero/-7deg targets but under different startup/field conditions.

Latest working TeleOp per-volley filtered median absolute errors:1=2.65deg,2=0.22deg,3=2.45deg,4=4.58deg,5=0.36deg. No eligible morning sample exceeds8deg; the largest eligible morning error is5.218deg in Auto2. There are no adjacent settled samples in the compared TeleOps with >1deg error on each side of a sign crossing, so no obvious large hunting is demonstrated in this filtered subset. This is not proof against oscillation outside the sample rate/windows.

Startup/calibration repeatability deserves attention: Auto2 shot2 median target-0.307deg, error-3.46deg and learned servo offset-7.035deg; Auto3 shot2 median target+1.141deg, error+3.95deg and learned servo offset-2.109deg. The learned offset differs4.926deg despite the same configured default and gain. Learned offsets are intended to adapt to startup readings, so this is not proof of a calibration bug; the repeatability and approach-direction dependence need a bench test before further gain increases.

Keep0.18 for a direct repeated-angle test. Reproduce target angles near-20,0,+75deg from both directions and across multiple initializations; verify analog/quad agreement and physical reference. One morning TeleOp still held about4.6deg error, so the accuracy target of roughly2deg is not met consistently.

Initializing TeleOp twice could consume the static handoff during the first Init and select the default during the second. The installed normal NextFTC lifecycle calls onInit once; these logs do not count Init attempts or record handoff-input selection, so they do not identify that as the cause. Other loss/reset or failure to apply the saved reference remains possible. A wrong field X/Y can affect shooting range checks while manual drive still feels normal; field-centric drive depends on heading rather than field translation. The handoff failure and range block are separate from measured turret tracking. No code changed in this comparison.

## Implemented handoff repair and requested gain0.23 trial

GlobalRobotData now publishes a synchronized complete immutable AutonomousReference (copied pose, ball count, turret snapshot, reference ID), alongside legacy compatibility fields. An independent store ID helps identify loss/recreation of the process-local store in future logs. Current autonomous producers publish through AutonomousHandoff2026; all six active field-autonomous Init paths explicitly clear old publications when beginning a new run.

TeleOp Init captures the reference read-only and verifies its turret snapshot passively. Repeated/replaced/cancelled Init cannot consume it. Only Play consumes the exact reference after applying its pose to Pedro; a stale acknowledgement cannot clear a newer publication. Private complete publication remains usable if a legacy flag/pose field is independently cleared. Fresh practice still uses configured start when no publication exists. Malformed claimed legacy handoffs fail Init instead of silently substituting the practice position. The reference remains process-local; this does not recover pose across a Robot Controller restart or unmeasured manual repositioning.

Init telemetry now states Starting pose source: AUTONOMOUS HANDOFF or PRACTICE DEFAULT. TELEOP_POSE_HANDOFF records selected source/pose, immutable reference ID, input legacy flags/store ID, consumption result and applied follower pose. AUTON_HANDOFF includes publication/store details. This closes the missing diagnostic evidence; it does not retroactively prove which event caused the morning loss.

User also explicitly requested OUTER_LOOP_KP0.23 (previous trial0.18, originally0.12). Trim limit remains8degrees. No additional path delays, firing gates, RPM maps or tip-wait timing were changed by this repair; the pre-existing local2.75-second timeout edit was preserved. One stale test reference was updated from the removed SHOOTER_FLYWHEEL_RPM_Low name to current SHOT_1_PRELOAD_RPM without weakening its fixed-preload assertions.

Validation: production compilation passed; TeleopHandoff2026Test32, AutonomousHandoff2026Test40, TurretController2026Test3634, ShotTable2026Test145 checks passed (3851 total). Test the direct transition on hardware: leave the robot at the autonomous endpoint, Init TeleOp, verify source AUTONOMOUS HANDOFF and actual ending pose; cancel/re-Init once, verify it stays unchanged; press Play and confirm firing is permitted at valid shooting distance. A later fresh TeleOp should use practice default after the reference has been consumed.
