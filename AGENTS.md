# Repository instructions

## Required hardware and configuration

- Resolve every device required by the selected opmode or subsystem mode during Init. Use `hardwareMap.get(...)` for required devices and let its exception surface immediately so the Driver Station reports the missing or misnamed device before Play.
- Avoid defensive null checks, `tryGet(...)`, catch blocks that swallow lookup errors, and dummy devices or default readings for required dependencies. If a required setting is invalid, raise a clear error at Init.
- Treat hardware as optional only when an explicitly selected mode is designed to run without it. Keep runtime recovery for devices that were found at Init and later give bad readings.

## BioBuzz expert skills and routing

- For robot coding, tuning, debugging, log analysis, or new subsystem work, read [.agents/skills/biobuzz-orchestrator/SKILL.md](.agents/skills/biobuzz-orchestrator/SKILL.md), then the relevant expert and file guides. This also provides explicit routing when repository skills are not shown in the session catalog.
- Default to active 2026 code. Older DECODE subsystems and disabled opmodes are references unless explicitly requested. Working source and current user instructions override dated guides.
- Preserve the approved held-RT behavior: a held trigger may start or restart shooting when firing permission returns. Do not introduce a mandatory release/repress interlock without a requested behavior change.
- Keep these skills in this repository only. For skill maintenance, use the orchestrator's validation guide and integrity checker; new team Java files need an owner and file guide.

## File ownership and guides

- `FastTippingWithPartnerTryFor4.java`: BioBuzz autonomous/pathing and vision. Read its [file guide](doc/file-guides/FastTippingWithPartnerTryFor4.md) before changing role selection, coordinated hive waits, random pickup, fixed RPMs, or parking deadlines.

- `LEDControlSubsystem2026.java` and autonomous Init LED integration: BioBuzz mechanisms/autonomous. Read the [LED guide](doc/file-guides/LEDControlSubsystem2026.md) before changing display priority, alliance animations, or the Limelight communication warning.

- `AutonomousShooterRpm2026.java` and competition-auto fixed RPM settings: BioBuzz shooting/autonomous. Read the [per-shot RPM guide](doc/file-guides/AutonomousShooterRpm2026.md) before changing selection priority, volley holds, or opmode-owned targets.
- `CloseShootingAloneWithTurret.java` and `HiveTipDecision2026.java`: BioBuzz autonomous/pathing and vision. Read the [close-alone turret guide](doc/file-guides/CloseShootingAloneWithTurret.md) before changing final-volley selection or post-shot tip detection.
- `CloseWithPartnerWithTurret.java`: BioBuzz autonomous/pathing. Read its [file guide](doc/file-guides/CloseWithPartnerWithTurret.md) before changing the turret partner routes or strategy timing.
- `FarWithPartnerWithTurret.java`: BioBuzz autonomous/pathing. Read its [file guide](doc/file-guides/FarWithPartnerWithTurret.md) before changing flower departures, garden interruption, or the global parking deadline.
- `HiveUpWait2026.java` and its `HiveVisionSubsystem2026` adapter: BioBuzz vision/autonomous. Read the [hive wait guide](doc/file-guides/HiveUpWait2026.md) before changing optional vision gating, timeout clocks, or result-driven branching.

- `AutonomousShotCoordinator2026.java` and autonomous gate preparation in `ShotSequenceController2026.java`: BioBuzz shooting/autonomous. Read the [shot coordinator guide](doc/file-guides/AutonomousShotCoordinator2026.md) before changing gate preopening, readiness scheduling, feed-relative departure, or asynchronous completion.

- `CloseWithPartnerShootingOnlyOnceWithTurret.java`: BioBuzz autonomous/pathing and vision. Read its [file guide](doc/file-guides/CloseWithPartnerShootingOnlyOnceWithTurret.md) before changing the one-volley partner strategy, third-tip hive decision, fallback, or pasted paths.
