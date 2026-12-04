# Optional hive-UP wait

Owner: BioBuzz vision/autonomous.

Sources: `util/HiveUpWait2026.java` (pure timer/result logic) and `subsystems/HiveVisionSubsystem2026.java` (`waitForUpOrTimeout` adapter and fresh camera evidence). Paths are under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`.

## Add the close wait

The current `CloseWithPartnerWithTurret` sequence remains timer-only. To opt in, replace its Trust Partner `new WaitUntil(() -> secondsSinceFirstVolley() >= partnerDelaySeconds)` with:

```java
waitForHiveUpOrPartnerTimeout(),
```

The private helper already supplies the NEAR face, the existing preload-feed-completion clock, selected partner delay, and shared logger. Its settings are `USE_HIVE_VISION_WAIT=true` and `HIVE_UP_SETTLE_SECONDS=0.30`. They affect the optional helper only. With vision disabled, that helper uses the existing timer alone. Settings are captured when the wait command starts.

Fresh confirmed UP for the expected face releases the wait after the settling period. A missed tag, wrong face/alliance, stale image, or camera/pipeline problem cannot use the last-known historical UP state. The continuous UP window is maintained during normal camera updates, so settled approach evidence can satisfy the delay upon arrival. Evidence before the chosen timeout reference does not count toward settling.

When the original timer expires without ready vision, the result is `TIMED_OUT`. An UP observation just beginning at the deadline gets its remaining settling time, at most one settling interval of grace. Renewed/flapping evidence cannot extend that grace indefinitely. On an expired deadline, losing vision releases by timeout. `TIMED_OUT` can therefore include UNKNOWN or unsettled UP; it is not proof that the hive is DOWN.

## Reuse for another tip

Use a separate `HiveUpWait2026` instance for each decision you want to inspect later. The same camera adapter accepts each point's face, timeout reference, timeout, settling delay, and vision enable switch:

| Wait point | Expected face | Timer reference | Timeout |
| --- | --- | --- | --- |
| Close Trust Partner, readiness for the third-tip volley | `Face.NEAR` | `firstVolleyDoneNanos` | `partnerDelaySeconds` |
| Far-with-turret opening, readiness for the second-tip volley | `Face.FAR` | `startPressedNanos` | `firstShotDelaySeconds` |

`FarWithPartnerWithTurret` now also provides the optional helper, with a replacement comment beside its opening timer. Its helper body is:

```java
return HiveVisionSubsystem2026.INSTANCE.waitForUpOrTimeout(
        "FAR_PARTNER_TIP_2", farHiveWait, Face.FAR,
        () -> startPressedNanos, () -> firstShotDelaySeconds,
        () -> HIVE_UP_SETTLE_SECONDS, () -> USE_HIVE_VISION_WAIT,
        logging::event);
```

The reference event must already have occurred when the command starts. The timeout is measured from that event, not added on arrival at the shooting spot. Both partner turret sequences remain timer-only until the helper is inserted.

## Future timeout-to-help decision

The wait only produces a result; it never feeds, shoots, drives, or selects a help route. Tomorrow, placing the existing `shoot(...)` after it gives vision-first/timer-fallback shooting. Later, follow it with `IfElseCommand` and inspect:

- `getResult()`: `VISION_UP_SETTLED`, `TIMED_OUT`, or `CANCELLED` after completion.
- `getLastObservation()`: fresh `UP`, `DOWN`, or `UNKNOWN` at completion.
- `hasSeenConfirmedUp()` and `getContinuousUpSeconds()` for diagnostics.

Keep the timeout action in the opmode, behind its own opt-in setting. Choose different timeout/settling parameters per wait; another detector/helper implementation is unnecessary. A conservative help policy can require timeout plus a fresh DOWN observation. DOWN requires `setClearHiveView(true)` at a genuinely unobstructed viewing position; default view-unknown behavior remains UNKNOWN. Decide an explicit fallback for UNKNOWN rather than interpreting missing tags as a failed partner tip.

## Logging and checks

The adapter logs `HIVE_WAIT_START` and `HIVE_WAIT_END`, including label/face, result, observation, timeout/reference elapsed time, settling duration and tag/frame diagnostics. Both partner turret opmodes also record cancellation before closing their loggers. Helper telemetry appears only after the optional gate has been used.

`HiveUpWait2026Test` covers both timeout references, settling/reset, late-tip grace, bounded flapping, disabled/stale vision, held-UP debounce, wrong face/alliance, per-command settings capture, cancellation and the unused optional hook. No camera I/O, historical-state authorization, or routing actions are added by the helper.
