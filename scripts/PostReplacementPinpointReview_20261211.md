# Replacement Pinpoint review — December 11

Session20261211_221218_661_Pickles2026Teleop_f2f83fee; paired match.csv/shot_detail.csv from Downloads folder of that name. Duration146.15s, three fed sequences. No robot code changes.

## Endpoint and measurement limits

User reports ending near autonomous start, including position and facing, but confirms the return was estimated by eye. Expected nominal54.178/8.75/−90deg; last logged43.1596/10.3147/−96.416deg. Logged displacement from first sample11.1275in; nominal differenceX−11.0184/Y+1.5647,heading−6.416deg. This is an apparent localization discrepancy conditional on the physical estimate, not a measured11in or6deg sensor error. A physical6deg misalignment by eye remains possible.

Previous old-Pinpoint run lasted271.87s, with nominal27.62in/19.49deg endpoint discrepancy against a different estimated180deg facing. New run is shorter and uses different driving, so smaller errors do not establish replacement-only improvement or complete resolution. Same logged software build2023fc23f501-df6337130e0e.

## Movement versus stationary behavior

Longest low-motion final interval138.94..146.15s: loggedX/Y change0.0008/0.0036in and heading−0.0492deg in7.21s. Other pause120.06..123.81s heading−0.0664deg; pause118.24..119.99s−0.0009deg. Those brief pauses do not show a large constant idle drift; they do not prove no slow gyro bias. Full logged cumulative heading−2526.40deg (about7net clockwise turns); total absolute turn4913.44deg. A small turn-scale error could accumulate, but mixed driving and an eyeballed endpoint cannot calibrate yaw scalar or distinguish rotation scale, tilt/vibration, initial-reference error and physical return misalignment.

No clear pose teleport. Largest sampled displacement9.81in over.124s; no dropped rows, malformed width, fault/fallback or missingSESSION_END. All3feeds finishFEED_TIMER_COMPLETE. No final all-zero encoder sample in this run, unlike the old log. Raw Pinpoint status, pod counts, firmware version and active yaw-scalar readback still unavailable in these CSVs.

## Turret

Feeding mean absolute error2.093deg,p953.417,max3.611. Sequence1 mean−2.06deg,sequence2−1.40deg,sequence3−2.89deg. Last valid target−12.868deg/measured−11.257deg gives−1.609deg tracking error; signed analog-minus-quad disagreement0.0123deg. Both encoders remain close at the endpoint and controller staysREADY/quadrature. All shots occur119.59..139s, so no early-versus-late shot comparison supports progressive turret drift.

Startup resolved center−5.2995deg, learned servo zero−7.98955deg, stable afterward. This resembles earlier standalone center variability and is independent of Pinpoint replacement; no new calibration/zero change is justified from this run alone. SmoothingOFF,P.43; recent local aim additionsOFF; elapsed aim compensationOFF; constantAimX−.5 remains.

## Shooter context

Only84 feeding frames: measured-target mean−5.49RPM,min−212.67,max+130.19;15.48% below−100 and2.38% above+100. These are frame fractions, not scored balls. No physical outcomes supplied. Three feeds are insufficient to retune the map from RPM alone.

## Next useful test

Mark the wheelbase center plus exact facing direction at Play. Keep robot still before Init and during calibration. Drive a representative60–90s loop and return to the exact marks. Photograph/measure any physical mismatch before Stop, then export both logs. Separately perform slow and normal-speed full-turn returns to the same taped heading. If measured heading accumulates error with turns but not a stationary hold, investigate turn response/mounting before touching the map; factory yaw scaling should not be changed from this mixed run. Keep present settings for comparison.
