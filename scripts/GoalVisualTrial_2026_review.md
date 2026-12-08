# Picture-based goal-interior aim trial

User-authorized picture-based trial, not measured goal geometry or confirmed shooting calibration.

The corridor is an approximate visual guide derived from the Pedro field artwork. It is not a measured goal opening, ball trajectory, or collision model. User explicitly approved picture-based changes. Original evidence stays in the ledger; new rows are labelled visual trials with unknown pose drift. RPM/feed settings are unchanged.

Projected aim bearings must cross X=52..63 at Y=54 (lower) and Y=92 (upper). The same target X must satisfy both mirrored poses; reference Y remains60/84. Only outlying anchors are moved.

92 original anchors reviewed plus 1 extra selected position(s); 17 changes. Large shifts are clearly experimental and need field retesting.

Rollback: `python3 scripts/build_goal_visual_trial_2026.py --disable` rebuilds the original map and visualizer. To re-enable/recompute: run the script without arguments.

| Robot X | Lower Y | Upper Y | Old target X | Trial target X | Delta X |
|---:|---:|---:|---:|---:|---:|
| 6.9571 | 15.1334 | 128.8666 | 59.6397 | 60.7070 | +1.0673 |
| 7.6639 | 11.9066 | 132.0934 | 60.6676 | 60.7571 | +0.0895 |
| 7.6829 | 22.1349 | 121.8651 | 59.5799 | 61.7256 | +2.1457 |
| 8.3641 | 14.0920 | 129.9080 | 60.1000 | 60.6544 | +0.5544 |
| 10.1108 | 33.0891 | 110.9109 | 60.4731 | 65.0969 | +4.6238 |
| 12.9820 | 22.7660 | 121.2340 | 61.6224 | 62.1499 | +0.5275 |
| 19.5422 | 31.6480 | 112.3520 | 60.5321 | 62.6453 | +2.1132 |
| 95.9323 | 27.1602 | 116.8398 | 54.0405 | 53.2171 | -0.8234 |
| 101.8277 | 30.5011 | 113.4989 | 51.5599 | 50.0558 | -1.5041 |
| 103.7344 | 15.0868 | 128.9132 | 54.4414 | 54.3066 | -0.1348 |
| 104.7459 | 12.6678 | 131.3322 | 56.0306 | 55.2699 | -0.7608 |
| 105.1069 | 19.0616 | 124.9384 | 56.9263 | 54.8497 | -2.0765 |
| 105.3962 | 14.5775 | 129.4225 | 55.9837 | 54.9602 | -1.0235 |
| 112.1189 | 31.2425 | 112.7575 | 57.0000 | 50.5347 | -6.4653 |
| 113.5968 | 16.4182 | 127.5818 | 57.5484 | 54.5863 | -2.9621 |
| 114.4505 | 14.5682 | 129.4318 | 58.0000 | 55.0020 | -2.9980 |
| 112.0902 | 14.1938 | 129.8062 | 57.3452 | 54.9787 | -2.3665 |
