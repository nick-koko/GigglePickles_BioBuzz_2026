# Hive-UP waits

Owner: BioBuzz vision/autonomous.

Sources: `util/HiveUpWait2026.java` (pure clock/result policy) and `subsystems/HiveVisionSubsystem2026.java` (cached-camera command adapter). All active competition turret autos use 100ms continuous UP confirmation with bounded same-streak grace.

`HiveVisionSubsystem2026.isCameraCommunicating()` separately tracks cached stream health for the autonomous Init LEDs, independently of tag/pipeline/alliance/face decisions. Hive observations and wait policies are unchanged. See [the LED guide](LEDControlSubsystem2026.md) for startup grace, warning timing and priority.

## Active wait points

| Opmode / wait | Face | Clock reference | Search timeout / cutoff |
| --- | --- | --- | --- |
| Close Alone, standard final CLOSE check | NEAR | Arrival/check entry | `LAST_SHOT_CLOSE_HIVE_MAX_WAIT_SECONDS=4.0` |
| Close Alone, Three Tip partner-pickup CLOSE check | NEAR | Arrival/check entry | `THREE_TIP_CLOSE_HIVE_MAX_WAIT_SECONDS=4.0` |
| Far With Partner, CLOSE check | NEAR | Arrival/check entry | `CLOSE_HIVE_MAX_WAIT_SECONDS=4.0` |
| Partner Shoots Once, CLOSE check before volley 3 | NEAR | Arrival/check entry | `CLOSE_HIVE_MAX_WAIT_SECONDS=4.0` |
| Close With Partner, automatic help decision | NEAR | Play | `PARTNER_HELP_DEADLINE_SECONDS=23.0` in current source |
| Far With Partner, opening shot | FAR | Play | Selected first-shot timer, default 10 seconds |
| We Shoot Once From FAR, opening shot | FAR | Play | `FAR_PARTNER_FIRST_SHOT_DELAY_SECONDS=10.0` |
| Fast Tipping, final random-pickup shot (both starts) | FAR | Play | `AUTON_DURATION_SECONDS - PARK_TIME_REMAINING_SECONDS` (currently 27 seconds); timeout skips the shot and parks |

Each opmode owns its UP-confirmation setting, now defaulting to 0.10 seconds. Existing timeout values, clock anchors, routing, fixed RPMs and parking deadlines are not changed by the faster confirmation policy. Current source/user edits take precedence over historical defaults. Close With Partner's manual Trust helper remains timer-only, measured from preload completion.

## Confirmation and bounded grace

The camera must provide two distinct fresh alliance-tag frames before confirming UP. Frozen/stale results, wrong face/alliance/pipeline, missing tags and unconfirmed detections cannot authorize shooting. Historical UP or the displayed UP held during a brief tag miss cannot substitute for current confirmed evidence. Settled fresh approach evidence may release a wait immediately; waits need not restart 100ms on arrival.

Before timeout, release as soon as the current UP streak reaches the configured confirmation duration. At timeout:

- No currently confirmed UP: finish `TIMED_OUT` immediately.
- Currently confirmed UP whose streak began by the deadline: allow only the remainder of that same confirmation interval. The deadline is fixed to streak start plus confirmation, capped at original timeout plus confirmation (at most 100ms extra with current defaults).
- Lost/stale/wrong-face/unconfirmed evidence during grace: finish `TIMED_OUT` immediately. A changed `upSince` timestamp also ends grace, detecting loss/reacquisition between command polls. Repeated reacquisition cannot renew grace.
- First UP confirmation after the original deadline earns no grace.

A late control-loop update can recognize an uninterrupted streak that settled within its permitted window. Normal scheduler latency is not a renewed search interval. Cancel freezes the result and reset clears all grace state. Existing global forced-parking logic may interrupt the wait and still takes priority.

## APIs

- `startSnapshotCheckWithUpGrace(now, timeout, confirmation)`: local arrival check, used by the three CLOSE snapshot decisions.
- `startDeadlineCheckWithUpGrace(now, reference, timeout, confirmation, useVision)`: same policy anchored to Play or another existing event. `useVision=false` retains pure timer behavior: no early release or extra grace even when tags are visible.
- `HiveVisionSubsystem2026.waitForUpOrTimeoutWithUpGrace(...)`: command adapter using cached current-face evidence and the supplied clock/enable settings. Used by automatic Close partner help and the FAR openings. Inputs are captured once when the wait starts; it makes no additional camera requests.

Legacy `startSnapshotCheck` / `startDeadlineCheck` and `waitForUpOrDeadline` remain available with their hard deadline behavior. Legacy `start` / `waitForUpOrTimeout` retain their original reference clipping and grace behavior. These unchanged APIs support existing tests and future callers; active vision waits explicitly opt into the new policy.

## Routing and logging

The helper observes evidence and returns `VISION_UP_SETTLED`, `TIMED_OUT` or `CANCELLED`; it never shoots or drives. Callers own timeout actions: local CLOSE checks divert FAR and skip remaining pickup; automatic Close partner help diverts FAR; FAR openings retain their timer-fallback shot behavior. Missing tags are not proof that the hive is physically DOWN.

The adapter logs `HIVE_WAIT_START` / `HIVE_WAIT_END` with label, expected face, result, observation, reference/wait elapsed time, confirmation duration, `up_grace`, `grace_deadline_s`, tag ID and frame age. Local command adapters include the same policy description in their route events. Keep separate wait instances for separate decisions; do not authorize actions from historical face state.

## Validation

`HiveUpWait2026Test` checks local/Play/preload clock references, short UP confirmation, bounded grace, lost/restarted/late-first evidence, disabled-vision timing, cancellation and actual command adapters for Close/Far partner waits. It retains legacy strict-deadline tests and reproduces the December 8 18:56 rejection under the old 300ms policy and acceptance at 100ms. `AloneTurretLastShot2026Test` and `PartnerOnceTurretAuto2026Test` verify the actual local adapters opt into grace and keep their routes/RPM choices. Camera tracker tests independently cover distinct-frame confirmation, stale/frozen data and alliance/face history.

## FAR help arrival policy

Timeout-driven help volleys now have an additional shot-entry guard in AutonomousShotCoordinator2026. Confirmed current FAR UP permits shooting. A fresh stream without confirmed tags waits one second, then parks without feeding. Unavailable vision retains a shoot-anyway exception, subject to the 27-second request cutoff and existing parking deadlines. Fresh no-tag UNKNOWN is explicitly distinguished from unavailable data through `getFarHelpObservation()`; this does not change global DOWN inference or the ordinary UP waits.

Fast Tipping Close start defaults to partner rescue of tip 2. It waits for NEAR UP until the Play-relative parking deadline rather than the local four-second search. D-pad Left opts into our rescue; Right selects partner rescue. The global deadline cancels the wait before parking.

Fast Tipping Close-start partner-rescue mode checks the fourth-tip/FAR side after random collection using the local `RANDOM_FAR_HIVE_CHECK_SECONDS` window (current default 8.0s). On timeout, positive counted inventory selects a NEAR third-tip rescue; empty inventory parks. That NEAR rescue uses the coordinator's one-second help policy. Far start and explicit tip-2 rescue mode retain their final FAR deadline wait.
