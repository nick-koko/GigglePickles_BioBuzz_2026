# Shot map explorer

Open `scripts/shot_map_visualizer_2026.html` directly in a desktop browser. It is a self-contained read-only page: no server, packages, network access or robot connection are required.

- Click the field or enter robot X/Y to inspect a complete automatic TeleOp map solution and its aim line.
- Color the field by mapped RPM, target X, or the local position-aim correction. The distance overlay follows the configured nominal range band.
- Inspect all active aim anchors in both Y halves. The opposite-half marker represents the shared mirrored calibration, not an additional measured trial. Provenance distinguishes confirmed aim from approved adjustments that still need retesting.
- Inspect the exact distance/RPM/feed rows and RPM curve. Selecting a distance row draws the corresponding distance ring; a distance row does not identify a unique robot position.
- Inspect the X-only fallback table separately. The position map can change the final target relative to this baseline.

The background is the BIOBUZZ2026-2027 field image shipped by Pedro Pathing Visualizer, pinned at commit4115cae8fb39ce559dcb13322fb4f0d0dad73b8f. Bottom-left origin, +X right, +Y up. The two white diamond markers are nominal RPM reference coordinates from TeleOp, not measured physical goal centers. RPM uses nominal distance; aim X does not feed back into RPM distance. A displayed RPM at an aim anchor is evaluated from the current distance table, not a measured RPM value independently attached to that anchor.

The image uses Pedro's current141.5-inch floor and1.25-inch image overhang on each edge. The full144-inch tile image is drawn from(-1.25,-1.25) to(142.75,142.75), then cropped to the0..141.5 inner floor. It is not stretched to the calibration bounds. The plotting envelope remains0..144 to show all existing data; the actual Pedro floor boundary is dashed. The robot's existing144-Y mirroring remains untouched. Some legacy/mirrored anchors can therefore lie outside the drawn floor; that discrepancy is displayed rather than silently rescaling or changing code.

Use the BIOBUZZ field checkbox and heatmap-opacity control to compare artwork and calibration. Asset provenance and the embedded Apache2.0 license are in the page footer and scripts/assets/pedro-biobuzz.

The page shows source defaults before operator trim/moving compensation and excludes manual tuning overrides, dynamic shot holds and fixed autonomous targets. During runtime those can differ from the page. The single-ball mapped feeder override is shown separately from the ordinary mapped feeder power. The current support/cap/taper and entry defaults are under "Current shooting code defaults."

## Refresh after calibration or default changes

From repository root:

```sh
python3 scripts/build_position_aim_2026.py --check
python3 scripts/build_shot_map_visualizer_2026.py
python3 scripts/build_shot_map_visualizer_2026.py --check
```

Reload the open page afterward. The source snapshot hash and position-map revision appear in the footer. The generator fails if the position ledger and generated Java anchors disagree. It reads active Java row declarations only; commented/superseded rows are excluded.

Implementation: `scripts/build_shot_map_visualizer_2026.py`, `scripts/shot_map_visualizer_2026.js`, and `scripts/templates/shot_map_visualizer_2026.html`. The saved HTML embeds all data, styles and scripts.

## Verification

```sh
python3 -m unittest discover -s scripts/tests -p test_shot_map_visualizer_2026.py
```

Seven tests cover strict active-row parsing, freshness/control IDs, Pedro floor/image geometry, offline control wiring and image-placement transforms, and Java/JavaScript lookup parity. Java parity requires current compiled TeamCode classes plus Node and Java; it skips when prerequisites are absent. On this checkout it passed658 cases /3290 numeric comparisons. The control wiring test uses an offline DOM stub, not a rendered browser. Local in-app browser preview was blocked by its file-URL policy; rendered layout has not been inspected through that surface.

## Picture-based goal-interior trial

The user explicitly authorized using the field picture as a trial, rather than measured shooting outcomes. The active trial adjusts17 anchors/extra positions to an approximate interior sight corridor:X52..63 at Y54 (lower) and Y92 (upper). These are image-derived guides, not certified goal geometry or a ball trajectory model. The visualizer draws orange guide slices and reports the projected bearing crossing. Use All aim bearings to inspect the whole anchor set. The line continues beyond the reference marker to clarify that the reference is not a predicted landing position.

There are93 active anchor locations after including the selected extra position, and all186 mirrored anchor bearings cross the guide. This does not certify every interpolated or unmeasured field position. Inspect their guide status individually. Some changes are large (up to about13in of targetX), so confirm the trial in practice. RPM/feed maps are unchanged.

The ledger distinguishes `evidenceType: visual_trial` with unknown drift from measured shot reviews. Provenance clearly labels these as unmeasured. Original shot records are preserved.

Recompute/enable: `python3 scripts/build_goal_visual_trial_2026.py`. Roll back: `python3 scripts/build_goal_visual_trial_2026.py --disable`. Both commands regenerate the Java point table and saved visualizer; deployment is needed to change the robot. Review `scripts/GoalVisualTrial_2026_review.md` for every before/after value.

## Current combined code trial and robot footprint

See scripts/ShotTrial_20261206.md for the final active experimental setup. The RPM curve overlays the previous table as a dashed line and the smoother current table in green. RPM restore uses `python3 scripts/build_shot_rpm_trial_2026.py --restore`; aim restore is separate. Neither is an automatic scoring improvement.

Constants.java records the user-confirmed full footprint17.5×12.75in INCLUDING intake, not drivetrain dimensions. The explorer draws it centered on the selected Pedro pose, with a separate heading input and forward arrow. Auton start loads the actual solo start parsed from CloseShootingAloneWithTurret.java. Standalone TeleOp defaults now match that pose; handoff remains the autonomous ending pose. Shared pod offsets are unchanged.

## Continuous far-side aiming and measured turret pivot

The final code applies the experimental rule to every computed TeleOp aim, including unrecorded poses. Current FAR_SIDE mode places the final target directly on Y54/92 and selects a smooth opposite-side interior targetX53..62. It overrides the preferred map; the preferred values/provenance remain visible for comparison. The earlier local-anchor-only limitation is superseded. ENFORCE_VISUAL_INTERIOR=false bypasses the global rule; VISUAL_AIM_FOR_FAR_SIDE=false selects the earlier clamp-only policy. See scripts/ShotTrial_20261206.md for the authoritative final settings.

The turret is8.25in from the back of the17.5in footprint, width-centered:0.5in aft of center. The footprint remains centered on the selected pose; the aim line now originates at the green turret-pivot marker. Changing heading rotates this half-inch offset in field coordinates. Nominal RPM distance remains tied to the robot center.
