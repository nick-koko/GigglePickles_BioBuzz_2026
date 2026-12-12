# Pre-shot readiness and turret damping trial — December 11

Enabled in Pickles2026Teleop after review of detail48/50. No shot-map or feed-speed changes in this trial.

- RT requests additional pre-feed positive-power reduction when overspeed exceeds100RPM: (overspeed−100)*.001, capped .15 and existing base power; existing actual-output slew remains. No reversal, startup intervention, or feed-time rundown. Release/stop/reverse withdraw request; shooter stop resets it.
- RPM must first enter ±100; retains qualification/preparation through ±150 with existing50ms fresh-sample dwell. Stale/gapped samples, nonfinite data, outside150 and large target changes discard qualification. Retention alone cannot earn first entry. Existing initial aim/range/motion checks remain.
- P .43, I .15, max integral7 and physical calibration retained. TeleOp feedback adds filtered velocity damping: Kd .015, maximum2deg, filter60ms; active only near a stationary bearing. Total feedback trim changes at most40deg/s, inside existing trim/travel limits. Intentional base target motion retains532.5deg/s limit. Autonomous excludes this smoothing.
- Actual feeding remains committed; feed-start RPM stays held; X/reverse/Stop retain priority and held RT can retry when permission returns.
- Detail CSV adds shooter_pre_shot_rundown_power and turret_feedback_damping_deg. Existing feedback trim, encoder disagreement, target, measuredRPM, outputpower and permission reason still recorded. CONFIG captures the new public settings.

## Verification

TeamCode compile passed. Focused suites: ShooterConfiguration6071, ShotTable376, TurretController3717, Logging183 checks. Nine Python converter tests passed. Tests exercise production output/gating, rollback, sample timing, direction/bounds and committed-feed isolation; they do not prove physical flight or servo dynamics. Logging fixture now uses actual RPM-trim array length instead of a stale hardcoded29 after the previously approved row removal.

## Next field run

Use normal Pickles2026Teleop. First repeat shots stationary at one position/heading; then approach a closer spot from farther away and hold RT as usual. Compare RT-to-feed times, first-ball trajectory, wheel overspeed and turret oscillation. Keep battery/load comparable. Send paired match and shot_detail files; note any long-wait volley or unusually high/low first ball. Startup learned servo zero differed between the reviewed sessions; this trial does not rewrite that calibration policy.

## Rollback in Panels

ShooterSubsystem2026.ENABLE_PRE_SHOT_RUNDOWN=false restores normal pre-shot power. Pickles2026Teleop.ENABLE_SHOOT_RPM_HYSTERESIS=false plus SHOOT_RPM_PREPARATION_TOLERANCE=125 restores the prior RPM qualification bands. TurretSubsystem2026.ENABLE_FEEDBACK_SMOOTHING=false restores direct P/I/assist correction. These switches are independent.

December11 user rollback after testing: TurretSubsystem2026.ENABLE_FEEDBACK_SMOOTHING=false. This bypasses both velocity damping and feedback-trim slew, restoring direct existing P/I/assist correction. P0.43, KI0.15, integralcap7, calibratedzero/absoluteoffset and original base-command rate retained. Trial implementation and diagnostic columns remain available but inactive. Shooter pre-shot rundown/RPM hysteresis and all shot-map updates retained.
