# 2026 turret setup and startup

Configuration lives in `TurretSubsystem2026`. The old 2025 turret and teleop are
unchanged. No hood servo or old shot tables are used. Existing shooter RPM and
chassis P/D/Pedro settings are retained.

## Choose a mode

For the standalone fixture, activate `pickles_biobuzz_turrettest.xml` and select
**TeleOp → Test → Turret Bench 2026**.
It uses `Lurret`, `Rurret`, the `back_left` encoder port, `analog_turret_encoder`
and the `pinpoint` on the Control Hub. Mount the Pinpoint on the part representing
the chassis so it turns with the base. Keep it still during Init for IMU calibration.

The bench starts in **MANUAL / SERVO ONLY** at Play, using the configured servo
center. Old encoder offsets cannot block a sweep. Init sends no servo commands.
A missing-pods Pinpoint status is expected on this fixture.

### Rebuilt turret calibration

1. During Init, center the turret by hand at its physical zero mark and press **B**.
   This captures analog phase and the current quadrature count without moving or
   resetting anything. Repeat B if the physical alignment needs correction.
2. Press Play. If the old servo mapping moves it off center, let it settle and press
   **Start** to learn servo zero from the captured analog reference and return to zero.
   D-pad left/right also adjusts servo zero in 0.5° increments.
3. Sweep and compare the displayed quadrature and analog angles. Both should increase
   with positive physical turret angle. An opposite sign identifies the corresponding
   direction setting to change before re-Init. Their magnitudes check the configured
   encoder ratio. The analog diagnostic unwraps successive readings independently
   of quadrature; an invalid sample requires a fresh B capture.
4. Compare preload with LB/RB, and encoder correction with X. Copy the displayed
   `SERVO_ZERO_OFFSET_DEGREES`, `ABSOLUTE_TURRET_OFFSET_DEGREES`, and applied
   `SERVO_DIFFERENTIAL_DEGREES` into `TurretSubsystem2026` when verified.

If the encoder direction has not been verified, use the stick and D-pad servo-zero
adjustment to establish servo center before using Start's analog-based correction.
The encoder ratio remains `81.0 / 45.0` if those gears are unchanged.

| GP1 control | Bench action |
| --- | --- |
| Right stick left/right | Continuous manual sweep; release holds target |
| D-pad up/down | Sweep speed: 15, 30, 60 (initial), 90, 120, 180, 270, 360°/s |
| A | Toggle manual / goal tracking; independent of encoder trim |
| Y | Return to target zero and select manual |
| B during Init | Capture hand-aligned physical zero, without servo commands |
| B after Play | Declare the held physical position zero, in manual with trim off; preserve servo outputs |
| X | Toggle encoder trim; enabling requires captured zero |
| Start after Play | Learn servo zero from settled analog angle and return to zero, in manual with trim off |
| D-pad left/right | Decrease/increase servo zero by 0.5° live |
| LB/RB | Decrease/increase total differential by 0.5° live; negative values reverse preload |

Bench adjustments are session-only and do not change the normal opmode settings
or export an autonomous handoff. Changing the normal subsystem's Panels preload
while the bench is running does not overwrite the bench's local adjustment.
Telemetry shows the applied differential, servo commands, commanded angle, both
encoder angles after capture, and the values to copy. It displays the servo zero
estimate from analog while trim is off; use it only with the turret settled.

Goal tracking uses the normal Minimal TeleOp start X/Y, starting heading plus
Pinpoint yaw, and the normal hive aim point. With the current defaults
(54.16, 8.5, 90°), rear-facing turret zero and ±130° travel, the hive initially
lies outside turret travel. Turn the base about 90° counterclockwise from above
to move the target inside travel, to about +84°.

When encoder trim is enabled, disagreement switches back to servo-only operation
without stopping sweeps or goal tracking. B can establish a fresh physical zero
and permit another trim test. Travel limits, rate limiting and preload always apply.

### Competition modes

Set `MODE` before pressing Init (in source or Panels). Changing mode, geometry,
encoder signs, zero calibration, or preload requires Stop and Init again.

| Mode | Hardware required | Left bumper | Turret behavior |
| --- | --- | --- | --- |
| `CHASSIS_ONLY` (default) | No turret hardware | Existing chassis turn toward the goal, with full translation control | No turret commands |
| `FIXED` | Both turret servos | Chassis aims accounting for the fixed turret bearing | Servos hold `FIXED_ANGLE_DEGREES`; no encoder reads |
| `TRACKING` | Both servos, quadrature and analog encoder | Optional shooter spin-up and range warning as configured | Tracks the selected goal continuously after startup; chassis translation and rotation remain driver controlled |

GP2 right bumper has the same aim-button behavior as GP1 left bumper. Continuous
tracking respects the configured turret travel limits. `CHASSIS_ONLY` also suits a turret that is mechanically locked
or disconnected. For a mechanically locked shooter pointing away from robot
front, set `CHASSIS_ONLY_SHOOTER_HEADING_DEGREES` to its robot-relative bearing.

In `FIXED`, the servos' own position control holds the mechanism. Encoder failures
do not prevent using this mode. Its position is open loop from the robot code's
perspective: check the actual shooter bearing and adjust
`SERVO_ZERO_OFFSET_DEGREES` as needed. A tracking calibration's learned servo
offset is shown in telemetry; it is not automatically copied into FIXED mode.

`FIXED_ANGLE_DEGREES`, rate limit, outer-loop P, and maximum trim can change live.
The fixed bearing used by chassis aiming includes the configured front/zero
orientation. Changing the fixed angle temporarily blocks feed while it settles.

## Startup and autonomous handoff

* Teleop Init only maps turret hardware and reads sensors. It never sends turret
  positions, changes servo direction/PWM, or resets the quadrature counter.
* With a valid autonomous reference, passive encoder reads include movement after
  autonomous Stop and throughout Init. Play resumes control without centering.
  Reference verification requires at least three fresh matching samples over
  `HANDOFF_CONFIRM_SECONDS` (0.15 s). An isolated bad analog reading keeps the
  reference pending instead of discarding it. If Play occurs while verification
  is pending, outputs and shooting remain blocked until it resolves. Consistent
  disagreement rejects the reference; continuously inconclusive checks time out
  after `STARTUP_TIMEOUT_SECONDS`. Recalibration movement only begins after Play.
* With no valid reference (practice, controller restart, or rejected handoff),
  Play commands the known center with the opposing preload, waits for settling,
  and establishes the encoder reference. Driving remains available. Turret aim
  and shooting are blocked until calibration succeeds.
  In addition to the existing motion/settling checks, analog phase must stay
  within `STARTUP_ANALOG_SPREAD_DEGREES` (2 turret degrees) over a fresh
  `STARTUP_ANALOG_STABLE_SECONDS` window (0.15 s), with at least three samples.
  Phase wrap is handled circularly. A spike or invalid sample restarts that window
  without learning servo zero or immediately faulting. Persistent bad readings
  still fail within the existing startup timeout; a stable wrong center still
  faults. Normal competition startup does not gain automatic servo-only fallback.
* RT held during calibration must be released and pressed again afterward.
* In FIXED mode, Play commands the fixed position and allows a settling delay
  before shooting. CHASSIS_ONLY preserves the existing shooting behavior.
* Stop never recenters the turret or toggles its PWM.

This relies on the team's procedure of pressing Play only when TELEOP begins.

The five current NextFTC autonomous programs (`BlueSideTest`,
`BlueSideFrontOfHive`, `RedSideFrontOfHive`, `AutonomousTesting`, and
`leavandpark`) calibrate during autonomous Init, wait for turret startup before
running their sequence, and save a fresh reference at Stop after Play. Their
paths and shot sequences are unchanged. TRACKING holds
`AUTONOMOUS_HOLD_ANGLE_DEGREES` in autonomous, since these paths already rotate
the chassis for shooting; it does not track the teleop goal coordinates in auto.
The emergency direct-drive autonomous deliberately clears the turret handoff and
does not initialize turret hardware; teleop then recovers after Play.

The handoff includes the quadrature offset, measured angle/current count, analog
phase, servo calibration, and both last servo commands. Servo zero is never
relearned from coasting movement during a handoff. Configuration changes, an
out-of-range position, or disagreement between quadrature movement and analog
phase reject the reference. The analog comparison helps detect count resets;
its repeating phase cannot independently prove counter continuity in every case.
The three validation settings above are captured at Init and must be positive.
Runtime encoder disagreement remains 8 degrees for 0.25 s with the existing
servo-only recovery. No signs, gearing, zero offsets or runtime gains are changed
by these validation checks. Detailed logs and telemetry show analog stable time,
window spread, handoff-pending state and handoff phase error.

## Mechanical and encoder settings

* Servo-to-turret ratio remains 1:1, so `SERVO_TRAVEL_DEGREES = 355` stays unchanged.
* Encoder ratio is `81.0 / 45.0 = 1.8`: 4096 shaft counts gives 7372.8 counts per
  turret revolution, or 20.48 counts per turret degree. This is derived at Init.
* `SERVO_DIFFERENTIAL_DEGREES = 2` is **total separation**: left +1 degree,
  right -1 degree. It applies during centering, tracking, and fixed holding.
  Individual commands are clipped at the configured travel limits, so separation
  decreases at an endpoint, matching the old behavior.
* For a front-facing turret zero, use
  `ROBOT_FRONT_TO_TURRET_ZERO_OFFSET_DEGREES = 0`. For a rear-facing zero, use
  `180`. `ROBOT_FRONT_RELATIVE_SIGN` maps field/robot angles into servo-angle sign.
* Verify `QUAD_DIRECTION_SIGN` and `ABSOLUTE_DIRECTION_SIGN`: both reconstructed
  angles must increase when the commanded turret angle increases.
* Encoder hardware defaults match the old robot: `back_left` for quadrature,
  `analog_turret_encoder` for analog, and `Lurret`/`Rurret` for servos. This code
  only reads the shared motor's encoder; it never changes that motor's mode,
  power, or direction. Current Pedro 2.1.2 Mecanum construction does not reset it.

Absolute phase repeats every 200 turret degrees, so cold calibration intentionally
centers first, then considers only physical positions inside the turret limits
near the known center. It does not guess an arbitrary initial angle.

Set the analog zero for the actual assembled gears before using TRACKING:

1. Use FIXED mode at zero to establish/check the intended mechanical center.
2. Read the analog phase at that physical reference. Tracking Init displays phase
   without commanding movement.
3. If that physical reference is turret zero, use
   `ABSOLUTE_TURRET_OFFSET_DEGREES = -ABSOLUTE_DIRECTION_SIGN * phase / 1.8`.
   Use the actual ratio if changed. Re-Init after editing the calibration.
4. Verify center and a small positive/negative angle before testing large moves.

Keep autonomous's held turret bearing consistent with the shooting direction
assumed by the existing chassis headings. A rear-facing zero is not automatically
compensated by rewriting autonomous paths.

Telemetry reports mode, startup state, handoff source, analog phase, measured and
target angle, servo offset/positions, target reachability, settling, and feed
permission. Calibration defaults to a 2-second settle and a 6-second timeout.
It faults if the centered analog estimate differs by more than 20 degrees from
the expected center. Correct phase/sign/mechanical setup rather than accepting
an unknown zero. A fault requires correcting the issue and restarting the opmode.

During tracking Init, compare **Turret analog phase (live)** with **Expected phase
at init center** while the turret is on its mechanical center witness mark.
Both readings are in encoder degrees and wrap at 360°. They remain visible and
the live reading continues to update after a calibration fault. With 81:45
gearing the same phase recurs every 200° of turret travel, so use the witness
marks to identify the correct physical alignment.

Target reachability and settled-angle telemetry are informational. Once startup
is valid, RT remains driver controlled; it does not wait for every aimed shot to
meet an angle/speed tolerance. Fixed-mode settling is time based because it has
no encoder requirement.

## Runtime encoder fallback

After successful startup calibration, `ENABLE_ENCODER_FALLBACK=true` keeps
positional servo aiming active if quadrature exceeds the travel guard or if
analog/quadrature disagreement exceeds `ENCODER_DISAGREEMENT_DEGREES` (8 degrees)
continuously for `ENCODER_DISAGREEMENT_SECONDS` (0.25 seconds). An invalid analog
signal for that duration also selects fallback. These settings are captured at Init.

Fallback uses the existing servo angle mapping, learned zero, preload, rate limit,
and travel limits, with encoder-based outer trim disabled. The servos still use
their own internal position control. Goal tracking and driver firing continue;
external measured angle/velocity become unknown and aim-ready stays false.
Telemetry status reports `SERVO_ONLY fallback`; basic logs emit a `TURRET_STATE`
event with `SERVO_ONLY`, and detailed logs retain raw phase and count diagnostics.

Fallback stays latched until a new Init and does not export an encoder handoff.
Teleop Init stays passive; a missing handoff requires calibration after Play.
Startup calibration/configuration failures still fault. This fallback addresses
runtime sensing trouble, not a mechanically stuck turret or lost servo power.
Analog is used as a phase consistency check, not an absolute fallback controller:
the 260-degree travel exceeds its 200-degree repeat period, and logged analog
glitches make automatic branch selection unsafe to trust without further testing.

Before match use, test on the robot with a temporarily low disagreement threshold
selected before Init (for example 0.1 degrees). Verify that
fallback is reported, the turret still follows both directions, firing works,
and Stop prevents further commands. Restore the default threshold afterward.

## Verification commands

Compile: `./gradlew.bat :TeamCode:compileDebugJavaWithJavac --offline`.

`scripts/tests/TurretController2026Test.java` runs on a desktop JDK with only the
production `TurretController2026.java`: no Android runtime or robot is needed.
It covers passive Init, missing/invalid handoffs, coasting, counter changes during
Init, fixed holding without sensors, preload, geometry, limits, and calibration
faults. `TurretShotSequence2026Test.java` runs against compiled production classes
and the Gradle compile classpath, without initializing hardware, to verify the
feed gate and release/repress behavior during recovery.

On the robot, verify these transitions before relying on the turret in a match:
default CHASSIS_ONLY before installation; FIXED hold with chassis LB aim;
standalone TRACKING recovery after Play; autonomous-to-teleop transition with
no Init movement; and transition while the turret is still settling. Software
tests do not verify encoder wiring, servo programming, actual gear phase, or
hub/SDK output behavior on the assembled robot.

## Gentle predictive aim

`TurretSubsystem2026.ENABLE_PREDICTIVE_AIM` is enabled for TeleOp. Translation lookahead is 0.06 seconds, capped at 2 inches. Rotation lookahead is zero. The total predictive correction is capped at 3 degrees, changes at up to 30 degrees/second, and uses time-based velocity (0.06-second time constant) and correction (0.04-second time constant) filtering with a soft 2 in/s translation deadband. Only the prediction correction is smoothed; ordinary aiming remains responsive.

Invalid velocity or a gap over 0.25 seconds clears prediction. If ordinary or predicted aim is outside travel, the adapter clears the correction and uses ordinary aim. Unreachable endpoint selection has a 5-degree switching hysteresis to avoid full sweeps from small blind-arc fluctuations. These do not add a firing interlock.

For a stationary comparison, set ENABLE_PREDICTIVE_AIM false in Panels; then compare slow lateral motion with it true. Check the reported prediction correction, mechanical motion, and scored shots. Desktop checks verify bounds and recovery, not physical accuracy. Current TeleOp aim X and RPM come from ShotTable; field-half target Y, driver RPM trim, and map-based moving RPM compensation remain active.

## TeleOp chassis reach assistance

With a tracking turret, hold either controller RT to request shooting and chassis reach assistance. GP1 LB or GP2 RB requests the same reach assistance without firing. The driver retains translation control; automatic heading control owns rotation while requested. Releasing all request buttons returns manual rotation. X/reverse suppresses RT-only assistance. Chassis/fixed modes retain their prior bumper-to-aim behavior.

The controller projects the selected calibrated goal bearing into turret travel, using the captured front offset/sign and limits. It chooses a nearby feasible chassis heading, 5 degrees inside the turret limit (`Pickles2026Teleop.TURRET_CHASSIS_ASSIST_MARGIN_DEGREES`). Existing endpoint hysteresis prevents small blind-arc noise reversing the chosen side. If the bearing is already inside that interval, it requests the current chassis heading rather than recentering the turret. Existing heading PID/damping/output caps apply. Translation and goal-distance selection are unchanged.

Holding RT still waits for current turret reachability and the 8-degree measured alignment gate before feeding; the 30–80-inch range gate remains independent. The assistant does not drive closer/farther, wait for flywheel RPM, or change autonomous behavior. Telemetry Chassis aim assist shows active mode and requested heading. First check bumper-only behavior stationary, then slow manual translation, then held RT with balls; verify actual chassis-turn direction on hardware.
