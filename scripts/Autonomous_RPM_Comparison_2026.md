# Autonomous RPM comparison

## Per-volley settings � December 4, 2026

Fixed targets now belong to each individual opmode, with one setting per volley
and separate settings for strategy/goal alternatives. See the
[per-shot RPM guide](../doc/file-guides/AutonomousShooterRpm2026.md) for the exact
parameter names. Editing a far-shot RPM no longer changes every far volley.

The conversion preserves the current targets: Close-start preloads 2941 RPM,
later Far shots 2945, and later Close shots 2933. Far With Partner With Turret
retains 2945 for preloads; the legacy Far With Partner retains its existing
2941 preload target. Each value is now a local literal that can be tuned
independently. Both Close Alone Far volleys explicitly select their own target.

For fully fixed operation, disable both `USE_SHOT_MAP` and
`USE_DISTANCE_BASED_RPM` in that opmode. Existing flag defaults, first-volley
override behavior, controller settings, paths and shot timings are unchanged.
The sections below are historical comparisons rather than current tuning values.


## Current defaults — November 24, 2026

All three autonomous programs request 3100 RPM for preloads and 3150 RPM for
later fixed-RPM shots. Their first-shot override defaults on. Readiness requires
150 ms within 75 RPM using fresh controller samples. A two-second maximum from
shooter start proceeds to feed on timeout. `SHOOTER_SPINUP_SECONDS` is an optional
minimum wait and defaults to zero. Both close opening paths keep their one-second
timeout; Far With Partner retains its path and partner delay. The shared fast
startup and 40 ms ramped candidate boost apply to these programs.

Each opmode exposes `SHOOTER_FLYWHEEL_RPM_CLOSE` and
`SHOOTER_FLYWHEEL_RPM_FAR` for independent fixed-RPM tuning. Both start at
3150 RPM. Preloads use the separate existing 3100 RPM parameter.
The selected later-shot target is requested before the approach to its shooting
waypoint. Close Alone selects the final target from its close/far garden-shot
option. Close With Partner selects far for the help-far volley and close for
garden/near-flower follow-ups. Far With Partner selects far after preloads and
close for its extended garden/near-flower shots.
With distance regression enabled, these parameters supply each location's
fixed fallback. The first-shot override continues to select the preload value.

Each autonomous shot call explicitly supplies its departure delay in seconds,
for example `shoot(0.8)`. Change that argument for the individual volley.
Departure is measured from the shot sequence's feed-start command; the full
feed duration remains controlled by `ShotSequenceController2026.FEED_SECONDS`
(1.0 second). Delays greater than the feed duration are also supported.
The selected RPM is held throughout feeding. First-volley completion and the
close partner timer update when feeding ends, independently of departure.
Park paths may begin early; motor shutdown waits for feed completion.
Logs include `SHOT_DEPARTURE_DELAY` and `SHOT_DEPARTURE_RELEASE` for each volley.

## Turret garden-first version — December 3, 2026

`CloseShootingAloneWithTurret` appears as **Start Close Alone With Turret**.
It starts at `(54.178, 7.7849, 270°)` and fires stationary using the same opening
3100 RPM/readiness strategy. The route is garden → far shot → far flower → far
shot → close flower → close shot → park. Far shooting remains at `(35, 120)`
with chassis heading 125°; the final close shot remains at `(42.924, 14.3419)`
with heading 247°. The visualizer update puts the garden pickup at
`(9.5532, 7.3203, 270°)`, with its six-inch retry backing up in +Y to
`(9.5532, 13.3203, 270°)`. Flower intake headings remain 90° far / 180° close.
The garden-to-far path holds 270° through 67.52% progress, turns to 125° by
83.76%, and holds that shooting heading through the end.

This version requires turret `MODE=TRACKING`, aims continuously after Play using
TeleOp's hive target selection, and retains the partner program's garden
timeout/backup retry. Each shot allows up to `TURRET_AIM_MAX_WAIT_SECONDS=0.75`
for measured alignment; after timeout it feeds if the turret controller permits
shooting, including servo-only runtime fallback. Alignment/timeout is logged as
`AUTON_TURRET_AIM`. Calibration faults still block feeding.

Vision initializes normally through `hardwareMap.get`, preserving hardware-map
errors for missing/misnamed configuration entries and normal SDK connection
warnings for a configured but disconnected camera. There is no explicit camera
connection abort and no hive-state gate on paths or feeding. Stale/unavailable
camera results report UNKNOWN. The original opmodes are unchanged.
The new garden-to-far and far-to-close-flower connections need field testing.

## Stationary shot tuning

Select **Auton Shot Spot Test 2026** under **TeleOp → Test**. Presets are opening,
far shot, far flower pickup, final close shot, and custom. During Init, GP1
D-pad left/right selects the location; Play declares that location/heading to
Pinpoint for manual placement. After the positioning auto, it instead inherits
the measured arrival pose and automatically selects that location. The chassis
is never driven by the shot test. Custom X/Y/heading can be edited in
`AutonShotSpot2026` in Panels during Init.

| Control | Action |
| --- | --- |
| GP2 D-pad up/down | RPM ±25 |
| GP2 D-pad left/right | Aim trim −/+0.25° |
| GP1 LB | Goal-point aim / fixed field direction |
| GP1 Y | Opening from stop / already running |
| A / hold GP2 A | Normal collection / intake capacity override |
| RT | Request one volley; holding does not repeat |
| X / RB / hold B | Stop / resume wheel / reverse (aborts an active volley) |
| GP2 LB | Flower intake up/down |
| GP2 Y | Save profiles while idle; also available during Init |
| GP1 Start + Back | Re-declare selected pose while idle |

Opening mode stops the flywheel after every volley and waits below the startup
entry threshold before the next spinup. Running mode keeps it on. Both use the
shared fresh-sample ±75 RPM/150 ms readiness gate with its two-second timeout,
then the autonomous turret alignment wait. The production gate/feed/boost
controller and powers are used, without the older experiment batch overrides.
RPM/aim edits are blocked while a volley is pending or feeding.

Goal-point mode applies a per-location angular trim after choosing the usual
TeleOp target. Fixed-field mode captures that target's field bearing when
selected and then compensates chassis rotation without compensating X/Y motion.
The file `auton-shot-spots-2026.json` in the Hub's FIRST/settings directory stores
the selected location, custom pose, and each location's RPM, trim and modes.
**GP2 Y explicitly saves**; Stop does not save edits automatically. These are
practice profiles and do not change competition RPMs or aim settings.

The test reuses a valid turret reference between practice runs; otherwise normal
calibration occurs after Play. A battery/hub reset can require calibration again.
It also preserves the latest measured pose between stationary-test restarts in
the same app session. Choosing a different location explicitly selects manual
placement. Starting a driving autonomous or the normal drive TeleOp clears this
practice pose so it cannot be reused after driving elsewhere.
The declared field heading must match the physical robot heading; the IMU does
not establish an absolute field heading after a reset. This program does not
initialize the Limelight or create a drivetrain follower.

Logs use `test_suite=AUTON_SHOT_SPOT`, with location/RPM/aim/timing settings in
the profile and settings events. Trial start/completion/abort, actual initial RPM,
pose declarations, RPM readiness and turret alignment results accompany the
existing shooter, feeder, beam and turret detail. The initial RPM distinguishes
an actual cold start from an already-spinning shot regardless of the selected
mode.

## Drive to a shooting-test location

Use **MoveToShootingTestSpotAuto** under **Autonomous → Test**:

1. Reset the robot to `(54.178, 7.7849, 270°)` and Init the mover.
2. GP1 D-pad left/right selects opening, far shot, far flower, or final close shot.
3. Play. At **ARRIVED**, the robot holds there; Stop and run **Auton Shot Spot Test 2026**.

The shot test inherits the selected location and **measured** arrival X/Y/heading,
including remaining waypoint error. It does not replace these with ideal target
coordinates. No volleys, collection or flower cycles run during positioning.
Opening stays at the start; final close uses a short start-to-shot line. Far shot
uses a shortcut to the competition's left-side corridor around the hive, and far
flower continues along the existing far-flower approach. These connecting routes
still need field testing. CUSTOM remains manual placement; no arbitrary route is
assumed safe.

Arrival requires ≤1″ position error, ≤3° heading error, ≤2″/s translation and
≤10°/s yaw for 150 ms. `MOVE_TIMEOUT_SECONDS=12` bounds the entire operation,
including waiting for localization. A timeout stops driving. A stopped-early or
timed-out move is flagged in the shot test and blocks shooting; rerun from start,
or explicitly declare a manually placed pose with GP1 Start+Back after Play.
Returning to the start before each new positioning run resets the field reference.

The mover's `.pp` exports are in `pedro_paths/MoveToShootingTestSpotAuto__*.pp`.
Rebuild them from the actual Java geometry with `ShotSpotMove2026Test
build/shooter-config-checks/move-spots.json` using the desktop test classpath,
then `python scripts/build_shot_spot_move_pp_2026.py`. The OPENING file has only
the start point because it commands no travel. Visualizer timing does not model
arrival gating or holding until Stop.

## Historical comparison — November 6, 2026

The three qualifier opmodes share fixed-RPM defaults from `AutonomousShooterRpm2026`:

* Close preload Low RPM: **3050**, in both `CloseShootingAlone` and `CloseWithPartner`.
* High RPM: **3150**, for all later shots in both close programs and every fixed-RPM shot
  in `FarWithPartner`, including its delayed first volley.

Each opmode has `USE_DISTANCE_BASED_RPM = false` by default. Both close opmodes also have
`USE_FIRST_SHOT_LOW_RPM_OVERRIDE = true` by default. Select the flags in source or Panels
before Play. The override setting is captured when the first volley starts.

| Distance regression | Close first-shot override | Close preload volley | Later volleys |
|---|---|---|---|
| false | either | 3050 RPM | 3150 RPM |
| true | true (default) | 3050 RPM | TeleOp regression |
| true | false | TeleOp regression | TeleOp regression |

Far With Partner has no Low override: its first and subsequent volleys use 3150 in fixed
mode, or regression when enabled. Its partner delay remains unchanged.

The close preload override covers spin-up, movement to the preload position, and the entire
first feed sequence. Continuous regression updates cannot replace Low RPM during that volley.
It is released only after the first feed sequence completes; later shots from a close location
do not reapply it. Normal later-phase commands also clear any remaining preload override.

Regression uses the shared TeleOp model and live configuration:

```text
target X = 58
target Y = 60 when robot Y <= 72; otherwise 84
distance = hypot(target X - robot X, target Y - robot Y)
flywheel RPM = 16.2 * distance + 2410
```

These are flywheel RPM values. Autonomous uses the equation and target selection without
importing the TeleOp shot table or GP2 RPM trim. Future TeleOp equation/target edits are shared.

## Comparison at planned shooting waypoints

The last column is the selected RPM with regression enabled and the default close-preload
override enabled. The raw-regression column shows what disabling that override would produce.

| Program | Shot | Planned robot X, Y (in) | Distance (in) | Fixed RPM | Raw regression RPM | Raw change | Regression + preload override |
|---|---|---:|---:|---:|---:|---:|---:|
| Close alone | Preloads | 54.1780, 11.0000 | 49.15 | 3050 | 3206.2 | +156.2 (+5.12%) | 3050.0 |
| Close alone | Far flower shots / optional far garden shot | 35.0000, 120.0000 | 42.72 | 3150 | 3102.1 | -47.9 (-1.52%) | 3102.1 |
| Close alone | Garden balls from close (default) | 42.9240, 14.3419 | 48.08 | 3150 | 3188.9 | +38.9 (+1.24%) | 3188.9 |
| Far with partner | Far preloads + far flower | 35.0000, 120.0000 | 42.72 | 3150 | 3102.1 | -47.9 (-1.52%) | 3102.1 |
| Far with partner | Extended plan: garden + optional near-flower shot | 42.9240, 14.3419 | 48.08 | 3150 | 3188.9 | +38.9 (+1.24%) | 3188.9 |
| Close with partner | Preloads | 54.1780, 11.0000 | 49.15 | 3050 | 3206.2 | +156.2 (+5.12%) | 3050.0 |
| Close with partner | Help-far branch: far flower | 35.0000, 120.0000 | 42.72 | 3150 | 3102.1 | -47.9 (-1.52%) | 3102.1 |
| Close with partner | Garden + optional near-flower shot | 42.9240, 14.3419 | 48.08 | 3150 | 3188.9 | +38.9 (+1.24%) | 3188.9 |

Repeated shots at the same waypoint are grouped. Coordinates come from current opmode source
and fixed values come from compiled defaults. Raw regression is about 3206.2 at the close
preload point, 3102.1 at the far shooting point, and 3188.9 at the later close point. With the
preload override on, the first value is held at 3050. Compared with the standardized High
setting, regression lowers far shots by about 48 RPM and raises later close shots by about 39.

## Runtime behavior

* Existing start/change commands retain their fixed RPM as fallback for that phase.
* With regression disabled, fixed targets remain Low for close preloads and High afterward.
* With regression enabled and no active preload override, RPM follows the current Pedro pose
  each loop while the shooter is enabled, including travel between shots.
* Toggling back to fixed restores the last fixed RPM requested by that sequence.
* Invalid pose/equation values fall back to the current phase's fixed RPM.
* Updates never start the flywheel during Init or restart it after a parking/Stop command.
* Paths, chassis headings, partner delays, spin-up delays, feed windows, boost,
  voltage compensation, and shot-start conditions retain their existing behavior.
  No speed-ready wait was added.

The comparison uses planned waypoints. Actual commands use measured pose and can differ if a
path ends early; close preload paths already have an existing 1-second timeout. Telemetry
shows the selected RPM mode, including `FIRST VOLLEY LOW OVERRIDE`, fixed/regression values,
distance, and existing target/measured flywheel RPM.

Compilation passed with `:TeamCode:compileDebugJavaWithJavac --offline`. The **119 checks** in
`scripts/tests/AutonomousRegression2026Test.java` cover standardized defaults, all flag
combinations, repeated updates throughout the first-volley override, release after completion,
normal regression, mode switching, shared TeleOp settings, invalid-pose fallback, and stopped
shooter behavior. They do not validate trajectories on the robot. The test's `--report` option
regenerates the numeric table above.
