# Turret diagnosis during Pickles2026Teleop practice

Deploy the updated code and run **Pickles2026Teleop** normally. No shooter tuning mode or separate turret bench routine is required. `RobotLogging2026.ENABLE_MATCH_LOG` defaults to true. Keep it enabled in Panels; the normal CSV now includes the diagnostic fields below even if detailed logging is disabled.

Drive and shoot as usual. Note any unusual volley number and whether the first, middle or last ball went left/right/high/low. A few stationary volleys with different chassis headings help separate target-angle dependence from driving motion. Do not hand-adjust or recalibrate the turret during an active run to create a test.

After Stop, download the session's normal log from `FIRST/logs2026`. The next basic CSV has **129 columns** (previously 126); the larger detail CSV also includes the new fields. Send the newest file and observations for analysis. Existing buffering/checkpoint/Stop saving behavior is retained; abrupt power loss is not a guaranteed save.

| Field | Meaning |
|---|---|
| `turret_target_deg`, `turret_measured_deg` | Existing requested target and measured turret angle |
| `turret_left_command`, `turret_right_command` | Last normalized positional-servo commands, not measured servo positions |
| `turret_raw_quad_ticks` | Cached raw quadrature count; unknown when that encoder is not used |
| `turret_raw_analog_phase_deg`, `turret_raw_analog_voltage` | Cached analog phase and raw voltage from the controller sample |
| `turret_feedback_error_deg` | Target minus measured angle used by the last feedback update; distinguishes it from a newer OpMode aim request |
| `turret_feedback_trim_deg` | Feedback correction applied to the rate-limited command after trim/travel-angle limits |
| `turret_trim_limited` | Requested feedback correction was limited by the trim cap or travel-angle clamp |
| `turret_encoder_disagreement_deg` | Absolute modulo-phase disagreement between analog and quadrature, expressed in turret degrees; unknown without a trusted calibration |
| `turret_learned_servo_zero_deg` | Current servo mapping zero, including startup calibration adjustment |

All new observations use cached controller state. Logging adds no encoder, voltage or servo hardware reads and does not change aim or firing permission. These fields can distinguish changes in commanded output, measured displacement, encoder disagreement and startup mapping. They do not establish scoring or a mechanical cause by themselves.

The accompanying shooter trial increases `RUNNING_SLEW_DOWN_PER_SECOND` from **1.5 to 3.0**, matching the existing up rate of 3.0. The running controller can remove excess power faster after boost/load ends; it does not actively brake the FLOAT motor. Turret P remains 0.33 and the current boost/map/feed settings are retained. This shared shooter setting applies to both TeleOp and autonomous.

## Enabled consistency trial

All three are enabled in Pickles2026Teleop for the next practice:

- `TurretSubsystem2026.ENABLE_INTEGRAL_TRIM = true`: P stays 0.33; KI 0.15 builds a correction capped at 4 degrees within the existing 8-degree total trim cap. Integration requires trusted tracking, chassis at most 1 inch/second and 3 degrees/second yaw, target rate at most 3 degrees/second, measured turret speed at most 10 degrees/second, command settled, analog disagreement at most 2 degrees and controller interval at most 0.15 seconds. Movement/untrusted tracking clears it; a target jump of at least 5 degrees resets it. Conditional integration prevents accumulating farther into output limits. Autonomous does not opt into chassis-stationary integral control.
- `Pickles2026Teleop.ENABLE_SHOOT_RPM_READY_GATE = true`: requires fresh samples within 75 RPM for 0.10 seconds before initial feeding, including gate preparation. Sample age limit is 0.15 seconds; repeated frozen samples cannot satisfy the hold. Held RT waits and recovers automatically. Actual feeding is committed and does not cancel on an RPM dip. X/reverse/Stop retain priority. Autonomous feeding permissions are unchanged.
- `ShooterSubsystem2026.ENABLE_RPM_RECOVERY_ASSIST = true`: TeleOp opts in at Play. While feeding, extra requested power is 0.001 times RPM deficit beyond 25 RPM, capped at 0.18, rising at most 2.0 power/second and falling at most 4.0 power/second. It replaces, rather than stacks with, the timed floor; normal controller slew and power limits still apply. It does not change target RPM. Other OpModes do not opt in and retain their timed boost. Stop clears the runtime selection.

New columns: `turret_integral_trim_deg` (last controller sample’s integral contribution), `shot_rpm_ready` (TeleOp initial readiness result), and `shooter_recovery_assist_power` (extra requested power before final motor slew/clipping). The old boost-request flag may still reflect sequence timing while actual applied timed boost is false in assist mode. Use the new assist field and CONFIG together when interpreting the log.

For rollback in Panels, turn off the corresponding boolean. Setting recovery assist false restores the existing timed boost; no map edits are needed. Change mode between volleys. These are practice tuning defaults, not proven scoring improvements. Download the new log after Stop and note results by volley.

## Follow-up tuning after log 21

All five approved follow-ups are active:

1. RPM entry still requires ±75 RPM for 0.10 seconds. Once gate preparation has started, fresh RPM within ±125 retains permission without restarting dwell. Outside ±125, stale/invalid readings or other failed start gates still cancel preparation. A new attempt must earn the entry band again. Actual feeds remain committed; held RT recovery is preserved. Panels: `SHOOT_RPM_PREPARATION_TOLERANCE`.
2. Recovery assist gain is now 0.0015 power/RPM, maximum addition 0.25, rise rate 4.0 power/second. Deadband remains 25 RPM and fall rate 4.0. Motor power clipping and running slew remain active. The assist still replaces the timed floor only in opted-in Pickles2026Teleop.
3. Turret integral pauses accumulation and retains correction through brief chassis/target/turret-motion disturbances. After `INTEGRAL_PAUSE_SECONDS` (0.30), sustained disturbance clears correction. Fault, untrusted sensor/control interval, unreachable target, disable, substantial target jump or reference/calibration change clears immediately. P stays 0.33, KI 0.15, integral cap 4 degrees and total trim cap 8 degrees. This changes retention, not calibration geometry.
4. `TURRET_CALIBRATION` records a cached one-time startup/handoff summary: source, settled startup analog phase, resolved center (or handoff current phase/restored angle), raw quad ticks, quadrature reference and learned servo zero. It performs no extra hardware reads and does not alter calibration math.
5. New basic/detail columns: `shot_rpm_gate_reason`, `shot_permission_reason`, `turret_integral_state`, `turret_integral_reset_reason`, `turret_integral_reset_count`, `turret_calibration_summary`. The CSV is now 122 columns. `TURRET_INTEGRAL_RESET` identifies actual nonzero correction resets; `SHOT_GATE_REASON` records changes while RT is held. The reset reason remains the last actual reset, while integral state shows current accumulation/pause status.

Run normal practice, Stop, then download the newest CSV. No new driver controls or separate test OpMode are needed. These are tuning trials; compare actual scoring and logs before treating the values as final.

## Feeding recovery and encoder diagnostics after log 22

The opted-in TeleOp RPM-assist mode now uses FEEDING_SLEW_UP_PER_SECOND=6.0 while actually feeding, controlled by ENABLE_FEEDING_FAST_SLEW=true. Startup and normal running profiles retain their prior settings; power reduction remains3.0/s. Gate preparation does not select the faster rate. Other OpModes without the recovery-assist opt-in retain their previous limits. Turning ENABLE_FEEDING_FAST_SLEW=false restores3.0/s during feeding.

Four fields were appended to the normal CSV: turret_encoder_signed_disagreement_deg (analog minus quadrature in turret degrees), shooter_power_request (requested power before final slew), shooter_slew_limited, shooter_active_slew_up_per_s. Existing applied_power shows the actual commanded output. Basic logs now have126 columns; detailed logs inherit them. All are cached observations with no extra hardware reads.

INTEGRAL_MAX_ENCODER_DISAGREEMENT_DEGREES is now exposed in TurretSubsystem2026 Panels/CONFIG, still2.0. Calibration remains3.255V / -117deg. The review found both relative scaling and upper-rail plateau effects; changing one scale constant did not improve the full dataset. See scripts/TurretEncoderScaleReview_20261206.md. P remains0.33 and maps are unchanged.

## Reliability changes after log23

Enabled in Pickles2026Teleop:

- HOLD_RPM_DURING_FEED=true captures the actual selected target when feeding begins. Pose changes, map lookup changes and moving compensation cannot change the target during that volley. Preparation remains live. Completion/cancel/Stop/Init release the hold; the next volley captures a fresh target. Geometric turret tracking is not frozen. The normal CSV logs actual target plus shot_rpm_held and held_shot_rpm; the moving-compensation columns remain the newly calculated, unheld candidate so differences are explicit.
- RPM entry is now100 RPM for0.05 seconds; preparation retention stays125. The physical0.10-second gate-open delay is retained. Fresh/finite sample and other initial gates remain; held RT recovery and committed feeds are unchanged.
- ENABLE_FEEDING_LOAD_SUPPORT=true adds up to0.06 feed-support power in the opted-in recovery mode, tapered linearly to zero by50 RPM above target. It shares the existing0.25 total assist cap rather than stacking a second floor. The normal feed6/s up and3/s down limits remain. Outside feeding, other OpModes without opt-in and Stop behavior remain unchanged. The requested support component is logged as shooter_feeding_load_support_power; total requested assist is still shooter_recovery_assist_power. These are before final motor slew/clipping.
- Basic CSV now129 columns, adding the hold flag, held target and load-support component. No separate test mode/button is required.
- Applied operator map candidates from log23: shot2 +33 base RPM (48.028656in ->3011.457315RPM) and shot4 +66 (50.574597in ->2990.577618RPM). Three conflicting older rows within0.5in were commented as superseded. There are43 active distance rows. Shared interpolation affects nearby shots. Aim map, turret P.33, calibration and firing alignment/motion gates were not retuned. See scripts/ShotMapUpdate_20261206_log23.md.

These combined practice changes require another scored/logged comparison. They target the observed delay/target variation/loading losses; no software test proves physical ball repeatability.
