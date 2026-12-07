# CloseWithPartnerWithTurret

Owner: BioBuzz autonomous/pathing (2026 autonomous sequencing, Pedro paths, turret integration).

Source: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/CloseWithPartnerWithTurret.java`.
Driver Station: **Start Close With Partner With Turret**, Autonomous / Comp.

## Default automatic vision plan

`USE_HIVE_VISION_WAIT=true` selects one automatic plan, captured at Play. No help/trust choice is needed during Init; strategy/delay D-pad inputs are ignored in this mode. X=Blue and B=Red still select alliance.

1. Shoot preloads at the 270-degree starting pose.
2. Pick up from the garden with the existing full-load interruption/retry logic.
3. Follow the looping garden exit to CLOSE `(42.924,14.3419,250 degrees)` and wait for fresh NEAR-face UP, continuously confirmed for `HIVE_UP_SETTLE_SECONDS=0.30`.
4. If UP settles by `PARTNER_HELP_DEADLINE_SECONDS=24.0` **after Play**, follow the tested CLOSE shooting / near-flower / optional final CLOSE shot / park sequence. The team's current `LATEST_FINAL_CLOSE_SHOT_START_SECONDS=25.0` remains in effect.
5. Otherwise select `HELP_SHOT_2_FAR_RPM`, follow `closeToFarShooting()` through the left X=35 corridor to `(35,120,117 degrees)`, shoot, and use `parkingFromFar()`. No flower pickup follows this timeout branch.

The 24-second clock is anchored to Play, not preload completion or arrival at the shooting spot. It does not grant extra late-UP settling grace. If the wait is reached after the deadline without qualifying current UP, it releases immediately to help. This governs the partner wait; it does not interrupt a path that is still active before arrival. After confirmed UP chooses CLOSE, the choice stays latched through that branch and does not later divert at 24 seconds.

DOWN, missing tags, stale/frozen frames, wrong face/alliance/pipeline, and UP first settling after the deadline all select FAR help at timeout. The code does not interpret missing tags as proof of DOWN. Limelight remains a required mapped dependency; disabling vision strategy does not hide missing hardware.

`HIVE_WAIT_START`, `HIVE_WAIT_END`, and `PARTNER_STRATEGY_DECISION` record the deadline, evidence, result and selected branch. Driver Station telemetry and the match log plan distinguish `AUTO_VISION_HELP` from manual plans. The new transit and direct FAR parking use the same corridor/parking geometry as Close Alone; the six seconds remaining after the default deadline must be verified on the field for transit, aiming, feeding and parking.

## Manual strategy when vision is disabled

Set `USE_HIVE_VISION_WAIT=false` before Play to use the existing choices:

- D-pad Up: Help Far — preloads, garden, FAR shot, near flower, CLOSE shot, park. The existing 4.75-second close-shot delay remains.
- D-pad Down: Trust Partner — preloads, garden, CLOSE shot after the selected timer, near flower, optional final CLOSE shot, park.
- D-pad Left/Right adjusts the manual partner timer. `DEFAULT_PARTNER_DELAY_SECONDS=17.0` is measured from preload feeding completion; `MAX_PARTNER_DELAY_SECONDS=25.0` is only the adjustment limit. These settings do not control automatic vision mode.

## Geometry and shooting

Both plans preserve the current garden coordinates, loop departure control, intake/feeder speeds, shot RPM flags, startup checks, 0.8-second feed-relative departure delays, logging and validated autonomous handoff. Turret aiming runs continuously. Fixed RPMs remain per-opmode/per-volley; see [the per-shot RPM guide](AutonomousShooterRpm2026.md).

Manual Help and Trust use their original routes. `closeToFarShooting` is an additional curve from CLOSE using controls `(35,20)` and `(35,85)`; FAR parking is a line to `(13,95.3931,0 degrees)`. Shooting headings remain FAR=117 and CLOSE=250. Reaching four balls can interrupt collection earlier than the nominal visualizer endpoint.

## Checks and visualizer exports

`HiveUpWait2026Test` covers the hard Play-relative deadline, stale/wrong-face/late-UP fallback, actual command adapter, route joins and no-flower timeout branch. `PerShotRpm2026Test` exercises both automatic and manual branches with distinct RPMs. Existing `PartnerTurretAuto2026Test` retains the broader manual geometry checks, including the previously identified near-flower parking start mismatch.

The exporter includes automatic `AutoVision` variants for settled partner UP (with/without the optional final shot) and `HelpFarAtDeadline`. Keep only NoGardenRetry files in `pedro_paths`. Manual Help/Trust exports remain available with their existing names. `.pp` timing cannot predict camera release; the runtime wait is omitted from fixed visualizer delays.
