# Lower close-wall aim update

Latest lower close-wall correction: LOWER_WALL_RIGHT_AIM_ENABLED=true / LOWER_WALL_RIGHT_AIM_X_OFFSET=+5.0. Full at robotX>=77.45/Y0..24,6in smooth fade on left/top (X71.45..77.45/Y24..30), within144in field. Uses actualY, never foldedY, so all upper-field tuning is untouched. Applied to finalX after picture blend/other regional corrections; Y/RPM/feed unchanged. Reason LOWER_WALL_RIGHT_X logged and diagrammodel mirrors Java. Existing point(77.458885,12.557480) finalX53.454864->58.454864. LowerWallAim2026Test verifies38 interior/boundary/fade/isolation/config checks; prior import expected target intentionally updated for this explicit correction. One-ball bonus125 andfeeder0.6 unchanged, tuningOFF.

Compilation and lower-wall,one-ball,existing-map,visual-policy,shot-control and7explorer Java-parity checks passed. Physical scoring remains a practice test; no deployment performed.
