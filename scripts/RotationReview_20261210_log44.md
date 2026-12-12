# Rotation test — log44

Three clockwise rotations,39.25s session. Operator confirms heading stops were approximate by eye. No counterclockwise full turn recorded.

| Pause | X | Y | Heading |
|---|---:|---:|---:|
| Start | 54.181 | 8.749 | -89.99° |
| After first clockwise turn | 53.998 | 9.621 | -88.10° |
| After small heading adjustment | 54.101 | 9.653 | -91.70° |
| After second clockwise turn | 53.897 | 9.795 | -94.01° |
| After third clockwise turn | 53.925 | 10.085 | -98.59° |

Steady start-to-end delta: X-0.256in,Y+1.336in,heading-8.60°. Reported total angular travel-1088.56°. No external accurate angular travel available, so no yaw-scale calibration is justified.

ReportedX stays close to its starting value; this does not support a gross pod-offset issue. Y shift can include actual chassis motion during rotation. Small pure-turn X closure does not rule out mixed-motion tracking problems in longer runs. Repeat using a precise straight chassis edge aligned to a long tape line, keeping the same physical center; pause after each turn. Keep current offsets/calibration unchanged. No code changed.
