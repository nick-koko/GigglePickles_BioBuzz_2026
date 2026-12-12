# Turret bench calibration — December 10, 2026

Candidate readings supplied by operator (not saved as competition defaults):

- SERVO_ZERO_OFFSET_DEGREES: -1.925
- ABSOLUTE_TURRET_OFFSET_DEGREES: -116.3748

Operator corrected all prior positive/negative approach labels: swap approach directions, keep numeric encoder readings as written. Initial servo-only return spread was nearly6degrees. After learning servo zero and enabling bench trim, ±45degree returns were within0.63degree; ±75degree returns still varied. Latest corrected approach records: actual positive75 -> quad-1.32/analog-1.29; actual negative75 -> quad-2.73/analog-2.75. Both persisted after10seconds.

Code review found bench X enabled proportional feedback but never enabled integralMotionAllowed or angleAssistAllowed. This prevented integral accumulation and settled-error assistance, so the old trim-ON bench was not a full competition-feedback test.

Bench fix: before each control update, allow existing integral and angle-assist logic only in MANUAL, with captured zero/trimON, finite valid heading/yaw, right stick centered within0.1 and absolute measured yaw<=3deg/s. Existing controller target/turret-speed, encoder-trust, dwell and output-limit guards remain. The standalone fixture assumes a stationary chassis; yaw does not detect sideways hand movement. Invalid/moving context and servo-only/field-tracking mode block these bench permissions. No production controller, gain, calibration, map, or competition OpMode behavior changed.

New telemetry: Stationary full feedback, feedback error/total trim, integral trim/state, settled assist/state, chassis yaw rate. Bench remains session-local and does not export calibration or CSV logs.

After deploying: keep chassis stationary; establish physical rear-facing zero using the existing B capture and verify/learn servo mapping as needed. X toggles full feedback. Repeat ±45/±75 -> Y, record both encoder angles after3and10seconds plus integral/assist states and physical zero alignment. Record fresh candidate values before ending. Do not treat saved candidates as final without physical/repeatability verification.


December10 completed bench trial: operator latest captured servo zero-2.690 and absolute offset-117.0507. With full bench feedback, 4deg I cap left persistent residual; operator tried7deg and confirmed repeated near-zero ±75returns. Production defaults now SERVO_ZERO_OFFSET_DEGREES=-2.690, ABSOLUTE_TURRET_OFFSET_DEGREES=-117.0507, INTEGRAL_MAX_TRIM_DEGREES=7.0. P remains0.43, KI0.15, totaltrim8deg, trust thresholds unchanged. Shared autonomous/TeleOp calibration; bench verification is stationary, not shooting/load certification. Elapsed aim compensation stays disabled. Actual I contribution/state already logged. Previous candidates-1.925/-116.3748 are superseded.
