# Log41 X tracking review

Source: `/Users/iansiple/Downloads/shot_detail (41).csv`. 54.70-second TeleOp; no shots fed. User confirms24-inch marks but uncertain stopping on either side.

| Stop | X (in) | Y (in) | Heading (deg) |
|---|---:|---:|---:|
| Start | 54.177 | 8.750 | -90.03 |
| First outbound | 55.003 | 30.957 | -90.76 |
| First return | 54.659 | 8.860 | -88.54 |
| Second outbound | 55.395 | 30.871 | -87.77 |
| Second return | 56.494 | 8.569 | -88.63 |
| First lateral outbound | 30.107 | 8.196 | -87.68 |
| First lateral return | 52.567 | 8.807 | -88.32 |
| Second lateral start | 55.436 | 8.914 | -89.09 |
| Second lateral outbound | 28.748 | 8.368 | -87.13 |
| Final lateral return | 55.826 | 9.175 | -88.65 |

Forward/backward portion changes reportedX by+2.317in. First return relative to initial is+0.481; second pair alone adds+1.836in.
First lateral pair closure is-3.927in; second lateral pair closure about+0.390in. These residuals can include actual under/overshoot.
ReportedX span during35–40s pause is only0.0129in. The evidence does not suggest autonomous at-rest X creep.

Diagnosis: motion-associated X discrepancy is worth isolating; current log cannot distinguish physical veering/endpoint error from tracking error. Do not derive a scale factor or time correction from this approximate test. Repeat forward/back while keeping one chassis reference aligned with a straight floor line; measure signed sideways physical endpoint displacement and compare with loggedX. A pure rotation test can separately test turn-related tracking with existing measured offsets retained.

Deployment note: gradual aim compensation was still active in this logged build (CONFIG flagtrue and actual source-3.9185 at end), though that overlay only changes aim and cannot create the logged odometryX difference. No robot source changed during analysis.
