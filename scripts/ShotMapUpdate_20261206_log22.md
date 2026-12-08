# Log 22 approved shot-map update

Session: 20261206_130746_133_Pickles2026Teleop_25eed38b

User confirmed +1.25 field inches to Aim X for shots 3,4,6,7,8,9,10,11,12; +50 RPM for shots 8/9; +62.5 RPM for shots 4/5/7. Shot 1 uses its requested +50 RPM. Shot 2 remains a successful reference.

Aim edits use local folded-X/Y anchors, not the global X-only fallback map. Corrected aims are approved tuning adjustments needing retest, not newly measured successes. Shot 2 is confirmed; RPM-only notes 1/5 do not invent confirmed aim data. Priority 2 supersedes older observations only within the existing one-inch local neighborhood. Generator accepted all 9 corrected anchors plus shot 2; there are now 84 active anchors.

RPM uses the existing distance map. Added six corrected distance anchors plus the successful shot-2 preservation anchor. Twelve older conflicting rows within 0.5 inch were superseded and retained as commented lines. There are now 44 active RPM rows. Feed powers remain 0.40/0.50/0.30. Fixed autonomous overrides and controls were not edited. Other consumers of the shared distance map can see interpolation changes.

| Shot | Aim X old -> new | Base RPM old -> new map lookup | Explicit RPM delta |
|---:|---:|---:|---:|
| 1 | 59.987 -> 59.987 | 2942.17 -> 2992.17 | +50 |
| 2 | 60.791 -> 60.791 | 2965.48 -> 2965.48 | +0 |
| 3 | 60.103 -> 61.353 | 3080.63 -> 3080.63 | +0 |
| 4 | 60.905 -> 62.155 | 3103.00 -> 3165.50 | +62.5 |
| 5 | 54.634 -> 54.634 | 3016.57 -> 3079.07 | +62.5 |
| 6 | 58.469 -> 59.719 | 2956.81 -> 2956.81 | +0 |
| 7 | 60.902 -> 62.152 | 3115.19 -> 3177.69 | +62.5 |
| 8 | 58.384 -> 59.634 | 2965.48 -> 3015.48 | +50 |
| 9 | 60.180 -> 61.430 | 2999.71 -> 3049.71 | +50 |
| 10 | 59.614 -> 60.864 | 2965.48 -> 3015.14 | +0 |
| 11 | 60.055 -> 61.305 | 2965.48 -> 2965.48 | +0 |
| 12 | 52.790 -> 54.040 | 2937.64 -> 2984.22 | +0 |

## Shared-distance interactions

Shot 10 is effectively the same distance as shot 8, so it also receives approximately +50 RPM through interpolation. Shot 12 is near shot 1 in distance and also receives an interpolated increase. Neither has a separate position-specific RPM override. Aim anchors remain position-specific; RPM stays distance-only.

## Superseded RPM rows

| Old distance | Old RPM | Replaced near shot |
|---:|---:|---:|
| 43.947728 | 2959.290 | 9 |
| 44.458668 | 3013.050 | 9 |
| 48.063183 | 2951.342 | 1 |
| 48.280685 | 2946.499 | 1 |
| 48.689274 | 2937.401 | 1 |
| 53.704465 | 3009.568 | 5 |
| 54.523668 | 3022.318 | 5 |
| 59.122560 | 3127.429 | 7 |
| 59.526256 | 3116.482 | 7 |
| 59.526526 | 3116.475 | 7 |
| 59.975567 | 3104.298 | 7 |
| 60.328308 | 3094.733 | 4 |
