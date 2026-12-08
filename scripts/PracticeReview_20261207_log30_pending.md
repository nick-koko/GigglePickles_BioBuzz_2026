# Practice log30 preliminary review

Source: shot_detail (30).csv, session20261207_193704_849_Pickles2026Teleop_38e5e3a4,123.917seconds.19sequence requests,17reached feeding,2cancelled duringpreparation (IDs2/18). No dropped rows. User provided15observations; mapping remains unresolved. Do not attach observations to logIDs or modify calibration until resolved. No robot code or map edits.

| Log sequence | Request seconds | X | Y | Heading | Tracked load | RPM | Feeder | End |
|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 1 | 5.88 | 33.02 | 130.22 | 90.4 | 4 | 3028.1 | 0.3 | FEED_TIMER_COMPLETE |
| 2 | 11.73 | 81.19 | 127.97 | 144.1 | 3 | 3015.2 | 0.3 | CANCELLED |
| 3 | 11.83 | 81.20 | 127.99 | 144.1 | 3 | 3010.6 | 0.3 | FEED_TIMER_COMPLETE |
| 4 | 20.24 | 81.00 | 9.39 | -132.4 | 4 | 3048.1 | 0.3 | FEED_TIMER_COMPLETE |
| 5 | 27.05 | 81.68 | 8.82 | -89.9 | 3 | 3058.8 | 0.3 | FEED_TIMER_COMPLETE |
| 6 | 33.19 | 59.57 | 130.71 | 169.4 | 4 | 2981.0 | 0.3 | FEED_TIMER_COMPLETE |
| 7 | 42.96 | 37.56 | 129.46 | 177.7 | 4 | 2992.3 | 0.3 | FEED_TIMER_COMPLETE |
| 8 | 48.24 | 47.28 | 125.18 | 167.4 | 2 | 2981.0 | 0.3 | FEED_TIMER_COMPLETE |
| 9 | 54.65 | 46.46 | 9.53 | -92.2 | 4 | 2993.2 | 0.3 | FEED_TIMER_COMPLETE |
| 10 | 65.89 | 51.61 | 6.21 | -8.8 | 4 | 3046.3 | 0.3 | FEED_TIMER_COMPLETE |
| 11 | 69.32 | 56.95 | 11.51 | -21.1 | 2 | 2995.0 | 0.3 | FEED_TIMER_COMPLETE |
| 12 | 76.59 | 58.88 | 119.08 | 83.4 | 4 | 2981.0 | 0.3 | FEED_TIMER_COMPLETE |
| 13 | 81.44 | 35.54 | 129.67 | 29.0 | 3 | 2992.3 | 0.3 | FEED_TIMER_COMPLETE |
| 14 | 85.63 | 34.37 | 128.01 | 164.6 | 1 | 2992.3 | 0.6 | FEED_TIMER_COMPLETE |
| 15 | 93.14 | 69.90 | 10.28 | -77.9 | 3 | 2992.7 | 0.3 | FEED_TIMER_COMPLETE |
| 16 | 98.70 | 62.39 | 7.52 | -1.2 | 4 | 3001.2 | 0.3 | FEED_TIMER_COMPLETE |
| 17 | 115.30 | 47.18 | 126.74 | 178.0 | 4 | 2981.0 | 0.3 | FEED_TIMER_COMPLETE |
| 18 | 119.27 | 35.52 | 130.24 | -164.6 | 1 | 2997.5 | 0.6 | CANCELLED |
| 19 | 119.37 | 35.51 | 130.23 | -164.5 | 1 | 2993.5 | 0.6 | FEED_TIMER_COMPLETE |

Confirmed normal feed0.4/0.4/0.3; one-ball feeder0.6. HeldRPM=true across257feeding SAMPLErows. Relative to log29, first-feed-sample medianabsolute turret error2.88->2.03deg andmax6.85->4.34deg; RPM P95deficit163.7->152.5, fraction>100RPMoverspeed15.7%->11.3%; underspeed>100RPM14.8%->15.2% essentiallyunchanged. These are differing positions/loads, not a controlled before/after. Overall median turret error1.57->2.78deg worsened even though P95improved4.78->4.00deg; do not claim all turret performance improved. Max9.01deg occurred during feeding in sequence17 after start; committed-volley behavior intentionally permits this.

Sequence17 rawvoltage falls10.33/10.064/10.374/10.492V at116.198/116.257/116.321/116.374s; filtered11.87/11.72/11.49/11.39V. RPM errors-67/-152/-24/+19 respectively. Physical cause (battery,connector,total robot current) cannot be distinguished from logs. Sequence8 has isolated10.855Vraw sample with12.38Vfiltered and+62RPM at49.377s. Do not tune globalRPM from those outlier loads without a fresh-battery comparison.

Counting: requests3hastracked3withfour-beammask15,8tracked2mask3,11tracked2mask7,13tracked3mask3,15tracked3mask11,17tracked4mask15,19tracked1mask1. Shooter-beam clear cues are not exact launches; some four-ball volleys contain5cues. User physical observations cannot be matched yet. Qualify any diagnosis accordingly. Entry guard is enabled and fresh entry-evidence events present.

Next recommendation after mapping: isolate mapheight corrections (wholevolleyconsistentlylow) from within-volleyrecovery/entrysettling, confirm exactphysical loads and inspect the distinct entry evidence at the reported overcount. Do not simply increase boost: existing overspeed samples already have recovery assist0. First-ballboundedsettling is active but can release at120ms witherror>3deg under original8deggate.
