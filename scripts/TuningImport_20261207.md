# Successful tuning import — December 7, 2026

Imported10 operator-approved reset-marker selections from log28. FinalX80 was explicitly selected for BOTH corner points (volleys54/58); eight other successful selections were retained. Tuning mode is OFF. The active25% picture blend and final regionalX trims were inverted before writing raw aim anchors, and the+45RPM distance bonus above60in was subtracted before writing rawRPM rows. Integrated TeleOp tests recover the intended final values once.

Nearby old distance rows within0.35in of a new distance were commented out; their source values remain beside the new calibration. Position ledger imports usepriority8 to supersede older nearby evidence. Rebuilding the continuous picture trial later is a separate experimental action and may change those calibrations.

| Volley | X | Y | Heading is in source log | Final target X | Final RPM | I / T / F | Drift inches |
|---:|---:|---:|---|---:|---:|---|---:|
| 1 | 38.616 | 8.923 | retained in ledger | 60.138 | 3052.4 | 0.40 / 0.40 / 0.30 | 0.0088 |
| 2 | 77.459 | 12.557 | retained in ledger | 53.455 | 2992.3 | 0.40 / 0.40 / 0.30 | 0.0049 |
| 3 | 53.720 | 10.465 | retained in ledger | 59.621 | 2992.3 | 0.40 / 0.40 / 0.30 | 0.0045 |
| 5 | 43.843 | 8.451 | retained in ledger | 60.768 | 3043.5 | 0.40 / 0.40 / 0.30 | 0.0036 |
| 16 | 33.012 | 9.167 | retained in ledger | 60.547 | 3100.0 | 0.40 / 0.40 / 0.40 | 0.0105 |
| 23 | 26.613 | 8.688 | retained in ledger | 62.074 | 3150.0 | 0.40 / 0.40 / 0.30 | 0.0033 |
| 32 | 20.119 | 8.716 | retained in ledger | 63.225 | 3180.0 | 0.40 / 0.40 / 0.30 | 0.0041 |
| 35 | 14.951 | 9.479 | retained in ledger | 62.896 | 3211.5 | 0.40 / 0.40 / 0.30 | 0.0055 |
| 54 | 10.339 | 10.982 | retained in ledger | 80.000 | 3275.0 | 0.40 / 0.40 / 0.30 | 0.0042 |
| 58 | 6.534 | 14.571 | retained in ledger | 80.000 | 3275.0 | 0.40 / 0.40 / 0.30 | 0.0059 |

Last corner capture58 had feeder0.60 because the tracked count was falsely1; its multi-ball map row retains0.30. User explicitly retained separate one-ball feeder0.60. Corner targetX80 replaces the originally recorded100 at58 and requires physical retest. No global shooter PID or boost changes were made: overspeed>100RPM samples had recovery assist already0, so increasing assist would not address both dips and overshoot. Sensor and feed consistency are addressed first.

Stack recovery now permits an already latched top occupancy plus TWO lower positions blocked for at leastmax(sustained confirmation, upper-stack confirmation), currently0.20s, to recover3. A third lower position recovers4. A lone middle-high beam cannot trigger this path. Fourth-ball fresh-entry confirmation is now0.10s rather than0.04s; sustained recovery obeys it too. Logs distinguish LATCHED_TOP_LOWER_STACK. This is still a sensor-derived estimate; overlapping balls or failed beams require hardware verification.

TeleOp B outtake reverses only intake; transfer/feeder hold zero, gate remains closed, held-RT reverse cancellation remains. Releasing intake-only outtake clears a missing entry position after fresh stable confirmation while retaining upper occupancy; explicit subsystem jam reverse retains its all-stage behavior.

Checks:141 counting checks including recorded late-stack replay;60 integrated import checks;201 shot-table/control checks;32 tuning checks;237 position-map checks;10737 visual-aim checks;171 logging checks;16 LED checks;7 visualizer/model parity tests. The superseded smooth-RPM experiment is marked inactive; its mathematical tests remain available.
