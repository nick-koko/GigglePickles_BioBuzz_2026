# LEDControlSubsystem2026

Owner: BioBuzz mechanisms/autonomous.

Source: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/LEDControlSubsystem2026.java`.

Both Prism drivers use required PWM devices `rgb_color_PWM1` and `rgb_color_PWM2`. All four competition turret autos call `beginAutonomousInit` in Init, update alliance and cached camera health in `onWaitForStart`, and call `endAutonomousInit` at Play and Stop. TeleOp and test programs do not opt into this display.

## Team settings

Edit the **AUTON INIT ONLY** block near the top of `LEDControlSubsystem2026`, or use Panels under that class. These settings are also registered with each auto's configuration logger.

| Setting | Default | Meaning |
| --- | --- | --- |
| `AUTON_INIT_DISPLAY_ENABLED` | `true` | Enable Init indicators. |
| `AUTON_INIT_RED_PRESET` | `PULSE_RED` | Red alliance animation. |
| `AUTON_INIT_BLUE_PRESET` | `PULSE_BLUE` | Blue alliance animation. |
| `AUTON_INIT_WARNING_PRESET` | `PURPLE` | Warning flash color/pattern. |
| `AUTON_INIT_WARNING_BACKGROUND_PRESET` | `OFF` | Between warning flashes. |
| `AUTON_INIT_CAMERA_STARTUP_GRACE_SECONDS` | `3.0` | Minimum time after Init before warning. |
| `AUTON_INIT_CAMERA_LOSS_SECONDS` | `1.0` | Sustained communication loss before warning. |
| `AUTON_INIT_WARNING_FLASH_SECONDS` | `0.15` | Length of each flash. |
| `AUTON_INIT_WARNING_GAP_SECONDS` | `0.15` | Gap between the two flashes. |
| `AUTON_INIT_WARNING_REPEAT_SECONDS` | `2.0` | Start-to-start double-flash period. |

Colors are named `LedPreset` choices; their PWM values are at the bottom of the class. Existing presets retain their values. Factory Pulse provides breathing, with fade speed fixed over PWM. Changing its actual period requires a custom animation configured over I2C, then selected using a `CUSTOM_0` ... `CUSTOM_7` preset. This implementation adds no I2C dependency. See [the Prism manual](https://www.gobilda.com/content/user_manuals/3118-2855-0001_user-guide.pdf), PWM control and Pulsing Animation sections; the team's product chart identifies Pulse hue as 1950–2199 microseconds.

## Health and lifecycle

`HiveVisionSubsystem2026.isCameraCommunicating()` tracks fresh advancing camera timestamps independently of tag visibility, hive state, pipeline, alliance and field face. Frozen, stale, absent or invalid results do not refresh health. The existing camera staleness setting applies before the LED's loss debounce. No tags or UNKNOWN hive state alone cannot trigger the warning.

After startup grace and sustained loss, purple/off double flashes replace the alliance animation. Reconnection immediately restores the current alliance animation. Ball count keeps updating underneath. Play/Stop removes the Init override, restoring range > alignment > stage > ball count. Initialization also clears the override to prevent leakage into another opmode. Missing required hardware mappings still fail normally; this indicator adds no autonomous wait or shooting gate.

`AutonomousInitLed2026Test` exercises actual subsystem methods with simulated PWM hardware: selection, grace, loss debounce, double-flash phases, reconnection, frozen/rebooting timestamps, no-tag/other-pipeline communication, configuration validation, synchronization and normal display restoration. Existing intake/LED and hive-wait tests cover retained behavior.
