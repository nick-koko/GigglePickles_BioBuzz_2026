# Autonomous fixed RPMs per volley

Owner: BioBuzz shooting/autonomous.

Shared selector: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/AutonomousShooterRpm2026.java`.
Competition opmodes are in the sibling `pedroPathing` directory.

Each of the six Close Alone / Close With Partner / Far With Partner opmodes (with and without turret) owns its fixed RPM literals. There are no Low/Close/Far target constants in the shared selector. Editing one opmode or one volley does not change another. Shot numbers include the preload volley and describe a full feed sequence, not an individual ball.

| Opmode family | Local fixed RPM settings |
| --- | --- |
| Close Alone, both versions | `SHOT_1_PRELOAD_RPM`, `SHOT_2_FAR_RPM`, `SHOT_3_FAR_RPM`, `SHOT_4_FAR_RPM`, `SHOT_4_CLOSE_RPM` |
| Close Alone With Turret, optional Three Tip Alone | `THREE_TIP_SHOT_3_FAR_FLOWER_RPM`, `THREE_TIP_SHOT_5_CLOSE_RPM` |
| Close With Partner, both versions | `SHOT_1_PRELOAD_RPM`, `HELP_SHOT_2_FAR_RPM`, `HELP_SHOT_3_CLOSE_RPM`, `TRUST_SHOT_2_CLOSE_RPM`, `TRUST_SHOT_3_CLOSE_RPM` |
| Far With Partner, both versions | `SHOT_1_PRELOAD_RPM`, `SHOT_2_FAR_RPM`, `SHOT_3_CLOSE_RPM`, `SHOT_4_CLOSE_RPM` |
| Far With Partner With Turret, additional fallback | `SHOT_3_FAR_FALLBACK_RPM` |
| Fast Tipping With Partner Try For 4 | Separate `CLOSE_SHOT_*_RPM` and `FAR_SHOT_*_RPM` settings; see [its guide](FastTippingWithPartnerTryFor4.md) for new-position regression estimates. |

The December 4 conversion preserves the values then in use: close-start preloads 2941 RPM; later Far volleys 2945; later Close volleys 2933. Legacy `FarWithPartner` preloads retain 2941 and `FarWithPartnerWithTurret` preloads retain 2945. These are starting values, not shared dependencies. The two later Close volleys in an extended far auto have separate settings even when their locations currently match. Help and Trust also have independent targets.

Each volley explicitly requests its own setting before the approach/shot. This includes Close Alone's second FAR volley, which formerly inherited the earlier FAR target. Branch choices that depend on the hive decision read the final Far/Close RPM when that decision has been made.

Far With Partner With Turret now shoots its preloads at Start. Its existing preload target remains 2945 for tuning at that location. After its close-flower pickup, a failed CLOSE-UP check requests the independent `SHOT_3_FAR_FALLBACK_RPM=2945`, shoots at FAR and parks without a garden pickup. A successful check uses `SHOT_3_CLOSE_RPM`, then the final garden load uses `SHOT_4_CLOSE_RPM`. The existing Far-flower target remains 2923.

Selection priority remains: enabled first-volley fixed override, then shot map, then enabled regression, then the current volley's fixed fallback. For fully fixed shooting, use `USE_SHOT_MAP=false` and `USE_DISTANCE_BASED_RPM=false` in the chosen opmode. `USE_FIRST_SHOT_LOW_RPM_OVERRIDE` retains its existing name for team familiarity; it now refers to that opmode's `SHOT_1_PRELOAD_RPM`, regardless of whether the value is lower than later shots.

RPM and mapped feed powers remain held for the full active feed. A request for the next volley during feeding takes effect after the previous feed finishes. No controller gains, boost settings, feed powers, paths, or timing parameters were changed by this conversion.

Init validates all local fixed targets as finite positive values and shows them in telemetry. The existing configuration logger captures the public per-volley fields and each sequence's actual target RPM.

The shot-location test tools still initialize their existing Opening / Close Shot / Far Shot presets from Close Alone With Turret: `SHOT_1_PRELOAD_RPM`, `SHOT_4_CLOSE_RPM`, and `SHOT_2_FAR_RPM`, respectively. A later Far volley tuned differently does not silently change the first Far test preset.

`PerShotRpm2026Test` walks actual production command trees with unique sentinel values for every local field and verifies the selected shooter RPM for all strategies, final-shot choices, and optional-shot skips. It skips driving/readiness waits using a stationary test follower; the other autonomous tests cover those behaviors. `AutonomousStartup2026Test`, `AutonomousShotMap2026Test`, and `AutonomousDeparture2026Test` cover startup readiness, selection/hold priority, and independent feed/departure timing.

`CloseWithPartnerShootingOnlyOnceWithTurret` owns `SHOT_1_PRELOAD_RPM`, `SHOT_2_FAR_RPM`, `SHOT_3_CLOSE_RPM`, `SHOT_3_FAR_FALLBACK_RPM`, and `SHOT_4_CLOSE_RPM`. The third-volley fallback shoots FAR and parks, skipping the fourth volley. Its values do not follow later changes to Close Alone defaults.

Its selectable FAR shoot-once role owns the additional `FAR_PARTNER_PRELOAD_RPM=2945`, separate from its Close-start preload RPM. Changing roles during Init resets the initial fixed override for that role; both use the same map/regression priority.
