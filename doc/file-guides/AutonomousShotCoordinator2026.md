# AutonomousShotCoordinator2026

Owner: BioBuzz shooting/autonomous.

Sources: `subsystems/AutonomousShotCoordinator2026.java` and `subsystems/ShotSequenceController2026.java`.

The coordinator owns autonomous shot scheduling, volley RPM holds, asynchronous completion and feed-relative departure. `ShotCommand` starts the readiness clock in `start()`, tests readiness and requests a shot in one update, then waits only for the configured departure time from actual feed start. It never releases a path based only on gate-request time. Completion runs exactly once after normal feed completion, even after departure; cancellation suppresses it. Never change departure values as part of shot-start optimization.

The three turret autos explicitly opt into early gate preparation. During Init the gate is open and all intake/transfer/feeder outputs stay zero. On arrival, callers arm preparation only at shooting waits/stages; existing post-path pauses overlap it. Translation <=2 in/s and rotation <=10 deg/s permit preopening; nonfinite velocities or movement close the gate before feeding. Starting another driving, collection or parking stage disarms it. An active volley retains its normal feed/gate behavior, including when the chassis departs. Stop/deadline cancellation closes and disarms. Flags `PREOPEN_GATE_DURING_INIT` and `PREOPEN_GATE_WHEN_STOPPED` default true, but callers must explicitly use the API; legacy autos, TeleOp and test opmodes retain their ordinary gate preparation.

`ShotSequenceController2026.prepareAutonomousGate` is inactive-only. It keeps gate preparation alive across idle updates without starting a sequence. Starting a volley consumes that preparation without resetting the intake's actual gate-command timestamp. The existing gate delay waits only the remaining elapsed time; a missing timestamp never authorizes feed. Motors stay stopped until a real shot request passes all gates. Do not infer ball launch or scoring from gate opening.

Logging: `AUTON_GATE_PREOPEN` events (open/close reason), inactive phase `AUTON_GATE_PREOPEN`, existing gate-open and feed-start timestamps. Init timestamps can be negative relative to Play. Coordinator configuration is registered by the three turret autos. Boost parameters, feed powers/duration, normal held-trigger behavior and turret tolerances are outside this change.

Validation: `AutonomousDeparture2026Test` covers single-update readiness/shot start, timestamp reuse, motion/invalid-velocity rejection, cancellation, asynchronous completion and unchanged departure timing. `ShotPassLimit2026Test` exercises actual fake motor/gate outputs for preopen and normal trigger behavior. `PerShotRpm2026Test` walks the new command without changing per-volley selection. The path exporter retains `settleBeforeShot` pauses in static review timing.
