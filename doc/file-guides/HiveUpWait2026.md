# Optional hive-UP wait

Owner: BioBuzz vision/autonomous.

Sources: `util/HiveUpWait2026.java` (pure timer/result logic) and `subsystems/HiveVisionSubsystem2026.java` (`waitForUpOrTimeout` adapter and fresh camera evidence). Paths are under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`.

## Close partner automatic help

`CloseWithPartnerWithTurret` now uses `USE_HIVE_VISION_WAIT=true` to choose the strategy during autonomous. After the garden and arrival at CLOSE, `waitForPartnerUpOrHelpDeadline()` uses `waitForUpOrDeadline` with `Face.NEAR`, `startPressedNanos`, `PARTNER_HELP_DEADLINE_SECONDS=24.0`, and `HIVE_UP_SETTLE_SECONDS=0.30`.

Fresh settled UP by the Play-relative deadline selects the normal CLOSE sequence. Otherwise the opmode crosses to FAR, shoots, and parks. UNKNOWN is a conservative help fallback, not evidence of DOWN. There is no late-UP grace in this deadline mode. Approach evidence can qualify if still continuously fresh, on the selected alliance and expected face.

With vision disabled, manual Help/Trust choices remain. The manual Trust helper uses only its selected preload-relative timer (`DEFAULT_PARTNER_DELAY_SECONDS=17.0`), never vision. Those timer settings do not shorten or extend the automatic 24-second deadline. See [the close partner guide](CloseWithPartnerWithTurret.md).

## Regular optional UP waits

The original `start(...)` / `waitForUpOrTimeout(...)` API retains its behavior for existing callers, including the optional Far partner helper: evidence is clipped to the supplied reference, and an UP observation just beginning at timeout receives a bounded remainder of its settling interval. A stale/lost observation at the deadline releases by timeout. The helper returns evidence; the caller decides whether timeout means shoot, help, or another action.

## Reuse for another tip

Use a separate `HiveUpWait2026` instance for each decision you want to inspect later. The same camera adapter accepts each point's face, timeout reference, timeout, settling delay, and vision enable switch:

| Wait point | Expected face | Timer reference | Timeout |
| --- | --- | --- | --- |
| Close automatic partner help | `Face.NEAR` | `startPressedNanos` | `PARTNER_HELP_DEADLINE_SECONDS` (hard) |
| Far-with-turret opening, readiness for the second-tip volley | `Face.FAR` | `startPressedNanos` | `firstShotDelaySeconds` |

`FarWithPartnerWithTurret` calls this helper before its stationary opening shot. `USE_HIVE_VISION_WAIT=false` selects timer-only behavior. Its helper body is:

```java
return HiveVisionSubsystem2026.INSTANCE.waitForUpOrTimeout(
        "FAR_PARTNER_TIP_2", farHiveWait, Face.FAR,
        () -> startPressedNanos, () -> firstShotDelaySeconds,
        () -> HIVE_UP_SETTLE_SECONDS, () -> USE_HIVE_VISION_WAIT,
        logging::event);
```

The reference event must already have occurred when the command starts. The timeout is measured from that event, not added on arrival at the shooting spot. The Far partner sequence retains its optional helper placement; the Close partner automatic plan is active as described above.

## Future timeout-to-help decision

The wait only produces a result; it never feeds, shoots, drives, or selects a help route. Tomorrow, placing the existing `shoot(...)` after it gives vision-first/timer-fallback shooting. Later, follow it with `IfElseCommand` and inspect:

- `getResult()`: `VISION_UP_SETTLED`, `TIMED_OUT`, or `CANCELLED` after completion.
- `getLastObservation()`: fresh `UP`, `DOWN`, or `UNKNOWN` at completion.
- `hasSeenConfirmedUp()` and `getContinuousUpSeconds()` for diagnostics.

Keep the timeout action in the opmode, behind its own opt-in setting. Choose different timeout/settling parameters per wait; another detector/helper implementation is unnecessary. A conservative help policy can require timeout plus a fresh DOWN observation. DOWN requires `setClearHiveView(true)` at a genuinely unobstructed viewing position; default view-unknown behavior remains UNKNOWN. Decide an explicit fallback for UNKNOWN rather than interpreting missing tags as a failed partner tip.

## Logging and checks

The adapter logs `HIVE_WAIT_START` and `HIVE_WAIT_END`, including label/face, result, observation, timeout/reference elapsed time, settling duration and tag/frame diagnostics. Both partner turret opmodes also record cancellation before closing their loggers. Helper telemetry appears only after the optional gate has been used.

`HiveUpWait2026Test` covers both timeout references, settling/reset, late-tip grace, bounded flapping, disabled/stale vision, held-UP debounce, wrong face/alliance, per-command settings capture, cancellation and the unused optional hook. No camera I/O, historical-state authorization, or routing actions are added by the helper.

## Hard local state checks

`CloseShootingAloneWithTurret` uses `startSnapshotCheck(now, timeout, settle)` after arriving at its final CLOSE shooting spot. This is a separate positive-UP routing check: it accepts fresh, continuously settled approach evidence, but never grants extra settling time beyond its local timeout. A late control loop may accept UP that settled before the deadline; UP settling only after it cannot qualify. DOWN or UNKNOWN times out to the opmode's FAR fallback. Regular `start(...)` and the partner command adapter retain their existing reference clipping and late-UP grace rules.

`startDeadlineCheck(now, reference, timeout, settle)` and `waitForUpOrDeadline(...)` expose the same hard policy with an existing reference such as Play. Regular optional partner waits keep their grace policy. Deadline checks accept only current UP that settled by the absolute cutoff; a later loop cannot qualify a tip that settled after it.

`FarWithPartnerWithTurret` uses the same local hard check after its CLOSE-flower pickup and arrival at CLOSE (`CLOSE_HIVE_MAX_WAIT_SECONDS=0.5`, `CLOSE_HIVE_UP_SETTLE_SECONDS=0.30`). Only fresh settled NEAR UP allows the CLOSE shot followed by garden collection and a final CLOSE shot. Otherwise it shoots the current load at FAR and parks, skipping the garden. There is no additional check before the final garden volley. The existing global 27-second parking deadline interrupts either branch.

`CloseWithPartnerShootingOnlyOnceWithTurret` in its D-pad-Up role uses `waitForUpOrTimeout` for `Face.FAR`, referenced to Play, with independent `FAR_PARTNER_FIRST_SHOT_DELAY_SECONDS` and `FAR_PARTNER_HIVE_UP_SETTLE_SECONDS`. This matches Far With Partner opening behavior. Its separate 20-second parking selection does not change that shooting wait. The default Close role still uses its local hard NEAR snapshot check before volley 3.
