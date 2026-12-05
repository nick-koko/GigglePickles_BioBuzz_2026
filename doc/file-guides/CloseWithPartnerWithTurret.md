# CloseWithPartnerWithTurret

Owner: BioBuzz autonomous/pathing (2026 autonomous sequencing, Pedro paths, turret integration).

Source: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/CloseWithPartnerWithTurret.java`.
Driver Station: **Start Close With Partner With Turret**, Autonomous / Comp.

This is a separate turret version of `CloseWithPartner`. It starts at the current `CloseShootingAloneWithTurret` start pose, facing 270 degrees, and shoots preloads without a chassis move. Shooting headings are 117 degrees at the far spot and 250 degrees at the later close spot. Flower pickups still face 180 degrees. Tracking aims at the selected goal throughout the run; each volley uses the same bounded turret-alignment wait as the close-alone turret auto.

Both partner strategies pick up from the garden first after shooting preloads:

- D-pad up: help far â€” preloads, garden, far shot, near flower, close shot, park.
- D-pad down: trust partner â€” preloads, garden, close shot after the partner delay, near flower, final close shot if time permits, park.
- D-pad left/right adjusts the partner delay. This delay is measured from completion of the preload feed, not from Play. The help-far branch retains its existing 4.75-second close-shot delay.
- X selects Blue and B selects Red during Init. Hive vision observes state; it does not gate paths or shooting.

The direct garden curve, start, pickup endpoint, and retry paths are copied from the current `CloseShootingAloneWithTurret`. The team's `closeShoot2` exit is a curve with a looping control point. The help route shares that first control point on its garden-to-far-shot curve, so both strategies initially back away along the same intake-friendly direction. It then uses the close-alone turret route's left corridor to the far shot, and its far-to-near-flower controls to return for the close shot. Shooting and flower XY positions retain the partner autoâ€™s locations. The old flower-first help paths are removed from this opmode.

`USE_SHOT_MAP=true` and `USE_FIRST_SHOT_LOW_RPM_OVERRIDE=false` match the current close-alone turret settings. Shared map rows, controller gains, and intake speeds are not copied into this file. Full-load collection interruption, feed-relative departure timing, logging, and validated autonomous handoff use the shared implementations.

Keep garden geometry synchronized deliberately when changing the close-alone turret pickup. `PartnerTurretAuto2026Test` compares those actual paths and verifies both loop departures, route continuity, pickup orientation, turret reach, and the partner timer. `test_partner_turret_routes` in `scripts/tests/test_export_pp_2026.py` checks that all six variants start collection at the garden, with FAR then CLOSE shots when helping. It compares the trust-partner flow with the original partner auto, allowing removal of the opening chassis move. The `.pp` exports show complete nominal routes; reaching four balls can end a pickup earlier at runtime.

The converted routes need a field run before competition use.

## Optional vision wait

`waitForHiveUpOrPartnerTimeout()` is available but is not called by the active sequence. Replace the timer-only Trust Partner wait with that one line to opt in. It returns settled-UP or timeout evidence through `partnerHiveWait`; the following sequence decides whether to shoot or take another action. See [the hive wait guide](HiveUpWait2026.md) for the per-point clocks, settings, and future timeout-to-help structure.

## Per-volley fixed RPMs

Fixed RPMs now live in this opmode as independent per-volley values. See [the per-shot RPM guide](AutonomousShooterRpm2026.md) for parameter names and map/regression precedence. Changing one volley does not change another or a different autonomous opmode.
