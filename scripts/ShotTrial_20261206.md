# Final experimental practice build

User authorized picture-based aiming and RPM smoothing for testing. This is an experimental shooting model, not confirmed scoring calibration.

## Aim at every position

Pickles2026Teleop calculates its preferred calibrated aim, then applies PositionAimTable2026.constrainTarget. The rule covers X-map fallback and unrecorded/interpolated poses, independently of the4in local calibration radius.

Active defaults:
- ENFORCE_VISUAL_INTERIOR=true.
- VISUAL_AIM_FOR_FAR_SIDE=true.
- Picture guide X52..63, lowerY54 and upperY92.
- Corner inset1in; smooth side transition18in.

The active FAR_SIDE rule selects a point directly on the picture slice. It aims across the opening: from the left toward the right interior, from the right toward the left interior, with a smooth tanh transition at X57.5. TargetX remains inside53..62. This intentionally overrides the preferred aim map; previous93 anchors (including17 visual edits) remain available as preferences/provenance/rollback. Manual tuning bypasses the continuous rule. Autonomous does not call this TeleOp rule.

Examples:
- Robot(5.3815,133.9876):target approximately(61.973,92).
- Robot(112.0902,129.8062):target approximately(53.021,92).
- Unrecorded robot(116,102):target approximately(53.014,92).

Set VISUAL_AIM_FOR_FAR_SIDE=false to use the earlier continuous corridor-clamp policy. It retains a preferred reference when its bearing crosses inside the guide, adjusts X where possible, and uses a direct-slice fallback for wrong-facing/degenerate/off-field references. Set ENFORCE_VISUAL_INTERIOR=false to bypass the continuous rule. Full aim rollback: `python3 scripts/build_goal_visual_trial_2026.py --disable` restores original anchor evidence and disables the continuous rule, then rebuilds the page. Re-enable/rebuild with that script without flags.

The picture slices/inset are not measured opening dimensions or collision geometry. These checks prove only the chosen2D geometric rule. They do not prove a ball clears a raised lip or scores.

## RPM, feed and timing

The43 distance rows use a reversible distance-weighted monotone fit, slope0..30RPM/in.41 RPM values changed, about-68.7 to+65.6RPM. This30RPM/in bound is a heuristic. Previous exact RPMs remain beside active rows and in scripts/shot_rpm_before_visual_trial_20261206.json. Restore RPMs only with `python3 scripts/build_shot_rpm_trial_2026.py --restore`.

Mapped feed stays0.40/0.40/0.30; exactly-one tracked-ball feeder0.60 remains separate. Feeding load support0.12, held volley RPM, manual tuningOFF, maps enabled, TeleOp gate wait0.05sec, motion limits12in/s and15deg/s with zero extra motion-settle dwell. RPM distance remains based on robot center and nominal60/84 reference. No physical pivot shift was silently added to that calibrated distance map. Autonomous fixed RPM/aim coordinates are unchanged; physical turret aiming uses the pivot correction below.

## Physical robot and turret

Full footprint17.5in length ×12.75in width INCLUDING intake, centered on the configured Pedro pose. Standalone TeleOp matches solo autonomous start(54.178,8.75,270deg). Place the robot at the autonomous start facing that direction. Saved autonomous handoff still uses its ending pose. Shared Pinpoint offsets are unchanged.

Measured turret center8.25in from the back, width-centered. Under the configured centered footprint, this is0.5in aft of robot center. Constants.java records those measurements. Static turret aiming, predictive aiming and TeleOp chassis-assist bearing now use the physical pivot. Predictive pivot velocity includes omega×offset. This shared physical geometry affects autonomous turret bearing too; its target coordinates/RPM overrides remain unchanged. The visualizer draws the robot-center marker and offset turret pivot separately, with aim line originating at the pivot.

Turret P0.32 (previous0.33), at user request. Other gains/trust thresholds retained. A half-inch pivot offset can introduce heading-dependent bias of roughly half a degree at normal shooting distances; it does not establish the sole cause of all observed misses or3-4deg tracking errors.

## Sensor/count changes

RECONCILE_COUNT_AFTER_REVERSE=true. After reverse is released, retain old occupancy briefly until fresh beams have been stable for POST_REVERSE_RESYNC_SECONDS0.10. Then rebase the top-down model, including downward count corrections after ejection. This handles both ejection and short jam reverse without treating every reverse press as an empty robot. Log reason POST_REVERSE_STABLE_BEAMS records from/to/mask.

LOWER_COUNT_EDGE_CONFIRM_SECONDS0.04 qualifies new lower/entry edges before they latch ball3/4; a brief flash is rejected. Set0 to restore raw lower-edge behavior. Existing sustained-stack recovery and upper-beam rules remain.

These changes cannot uniquely distinguish three balls covering four sensors. Stable overlapping beams and holes can remain ambiguous. Count recovery reasons and raw beams are logged; field tests with known actual loads are still needed. No sensor hardware is made optional and no dummy values were added. One pre-existing counting-test failure was its obsolete0.50 intake-feed expectation; assertions now compare the actual configured defaults. Historical upper-beam replay isolates the old lower-edge mode, while new tests exercise the enabled debounce.

## Logging and verification

Actual corrected targetX/Y and source reason are in every normal sample. SHOT_SETTINGS additionally records preferred_aim_x/y and goal_rule. CONFIG includes the continuous guide settings and measured geometry. Existing RPM, assist, beams/counts/recovery, servo/encoder and motion diagnostics remain.

TeamCode compilation passed. Latest checks:continuous aim10672, intake counting124, pivot geometry17, turret controller3659, prediction312, TeleOp/shot table200, logging171, autonomous handoff40, intake/LED16. Explorer checks7 (including658 Java/JavaScript cases and5329 field positions), position builder11, visual-trial3, RPM-trial4 and log converter9 passed. Generated Java/page freshness and diff checks passed. Hardware scoring/layout rendering are not established by these software tests.

Refresh scripts/shot_map_visualizer_2026.html to inspect the final configuration. Detailed original trial tables remain in GoalVisualTrial_2026_review.md and ShotRpmVisualTrial_2026_review.md.

## Pivot baseline comparison

TurretSubsystem2026.ENABLE_PIVOT_COMPENSATION now defaults false at the user’s request to isolate misses that appeared after the offset change. The picture-based aiming experiment remains enabled and its target values are unchanged. Bearings use the Pedro pose origin in ordinary aiming, prediction, and chassis assist. The visualizer mirrors this setting. Physical origin calibration is still needed before re-enabling compensation. This does not establish that the offset caused the misses.


Latest selected trial: turret pivot compensation ON; continuous picture-based override OFF. Retain the 17 experimental local points at halfway Target X between original evidence and full picture-derived point; reference Y stays60/84. For example (112.0902,129.8062) uses anchor X54.978741 instead of original57.345239 or full picture52.612243. Original evidence is preserved. RPM/feed settings were not retuned in this change; visualizer now includes the existing +75RPM distance bonus. Build, integrated aim/logging checks and visualizer parity passed.


Latest user correction: continuous picture blend is ON with VISUAL_TARGET_BLEND=0.5, applied to BOTH target axes after the current local-map lookup. Current local map retains17 halfway-X experimental anchors. Final X is currentMapX + 0.5*(fullContinuousPictureX-currentMapX); final Y is57 lower/88 upper (halfway60->54 and84->92), including those17 positions. Y is blended once at runtime, not stored again in the X-only anchor rows. Turret pivot compensation remains ON. Setting blend0 restores current-map targets;1 selects full continuous picture. Both raw preferred and actual final target remain logged. Visualizer uses identical formula and Java parity passed. Coordinates halfway between targets are an experiment, not a guarantee of physical clearance.


Latest blend adjustment: VISUAL_TARGET_BLEND=0.25. Final target is75% current table (including the existing17 halfway-X anchors) and25% full continuous picture target in both axes. Final Y58.5 lower/86 upper. Turret offset remains enabled. Raw anchors/RPM/feed were not changed by this adjustment. Visualizer regenerated.


Latest regional tune: final targetX +1.5 in the X0..24 / foldedY0..24 corner tile, fading to zero over24..30in, mirrored across field halves. At(10.6,5.4), final aim changes(61.228164,58.5)->(62.728164,58.5). Turret offset ON and continuous75/25 table/picture blend unchanged. Distance bonuses stack: <=57in +0; >57 through60 +75; >60 +150. Existing raw RPM table not rewritten. Diagram regenerated and Java/model parity passed.


Latest physical-reference correction: user confirmed Pinpoint pod offsets reference wheelbase center and turret pivot is1.5in FORWARD of that center, width-centered. Constants.TURRET_PIVOT_FORWARD_OF_WHEELBASE_CENTER_INCHES=1.5 now directly controls aim origin; full17.5in footprint no longer determines the pivot. ENABLE_PIVOT_COMPENSATION remains true. Shared normal/predictive aim and chassis assistance use the corrected pivot; predictive yaw velocity includes omega cross(+1.5,0). Pod offsets/start poses/RPM/map tuning unchanged. Visualization uses the same pivot, retains8.25in-from-back for footprint drawing only, implying a footprint center2in ahead of wheelbase center. Robot drawing is shifted accordingly without shifting the pose marker. Tests89 geometry,312 prediction,171 logging,10704 continuous aim and7 explorer tests passed. Previous-0.5in aft assumption is superseded.


Latest user rollback removes only the last extra+75RPM above57: ADDITIONAL_RPM_BONUS=0. Original DISTANCE_RPM_BONUS=75 strictly above60 remains. Thus <=60 adds0, >60 adds75 to base. All turret geometry and aiming corrections remain unchanged; diagram rebuilt. Distance boundary tests and explorer Java parity pass.


Latest confirmed change: DISTANCE_RPM_BONUS=45 strictly above60in (previously75); additional above57 bonus stays0. <=60 unchanged. Diagram rebuilt; compile,18 distance-boundary checks and7 explorer checks pass. Requested upper-field two-square aim adjustment and corner RPM correction remain pending signed-X/net-RPM clarification; no new regional edit from that request has been applied.


Latest approved aim correction: UPPER_RIGHT_AIM_ENABLED=true / UPPER_RIGHT_AIM_X_OFFSET=+1.5 applies AFTER continuous picture blend over X72..120/Y120..144, covering both requested upper tiles including(88.0055,136.3292). Six-inch product-smoothstep fade outside left/right/lower boundaries (X66..72,120..126,Y114..120); no mirroring to lower field. Reason adds UPPER_RIGHT_X; actual final target remains logged. Y and RPM unchanged. Previously confirmed distance bonus remains+45 strictly above60in; requested corner RPM+33 was explicitly cancelled/ignored. Diagram/model matches Java. Integration checks cover interiors,boundaries,fades and absence in lower half.
