# December 11 RPM blend and valley repair

Approved: lower point62.665/8.035 net+40RPM; lower92.9981/14.6821 net+50RPM. Both independent upper/lower distance-curve valleys limited to10RPM below each preceding peak by raising low rows, preserving successful higher rows. SharedSHOTS/autonomous tables, aims and feed powers unchanged.

First target: old2992.317337487 -> new3032.317337487. Curve repair contributes30, so the smooth local overlay contributes10 at center (not another40). Second target: old3053.647206010148 -> new3103.647206010148, localoverlay50. Both overlays are physical lower-field only, radius6in/cubic smoothstep, half overlay at3in,zero6in. Old protected zero trim nearby92.9981 is retained as history but cannot dilute the new additive overlay. Upper curves receive valley repair only.

| Side | Goal distance | Old base RPM | New base RPM |
|---|---:|---:|---:|
|lowerRpmPoints|50.552996|2992.317337|3022.317337|
|lowerRpmPoints|51.183438|2992.317337|3022.317337|
|lowerRpmPoints|51.691255|2992.317337|3022.317337|
|lowerRpmPoints|52.224352|2992.317337|3022.317337|
|lowerRpmPoints|52.736741|3004.908717|3022.317337|
|lowerRpmPoints|61.000000|3099.129057|3103.990288|
|lowerRpmPoints|61.217792|3087.177920|3103.990288|
|upperRpmPoints|50.552996|2992.317337|3022.317337|
|upperRpmPoints|51.183438|2992.317337|3022.317337|
|upperRpmPoints|51.691255|2992.317337|3022.317337|
|upperRpmPoints|52.224352|2992.317337|3022.317337|
|upperRpmPoints|52.736741|3004.908717|3022.317337|
|upperRpmPoints|61.217792|3105.000000|3123.990288|

Panels flagENABLE_LOWER_LOCAL_RPM_TRIMS rolls back only the local additions; curve repair is a source-table change. New scalar configuration is logged automatically; automaticMapRpm/actual target/source include position RPM. Manual tuning final RPM and committed-volley held target still win.

Verification: TeamCode compile, ShotTable2026Test578 checks, SideRpmCurves2026Test1939 checks, seven visualizer tests including Java/JS parity. Side-curve test previously assumed upper exactly matched legacySHOTS and lower was always a fixed−20 experiment; now uses explicit independent linear calibration fixtures to preserve interpolation/side-selection/rollback/TeleOp integration checks without freezing obsolete tuning.
