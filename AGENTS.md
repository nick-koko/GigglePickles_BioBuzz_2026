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
