# TA2D2

Reusable Java utility library for FIRST Tech Challenge (FTC) robots.

## Included Utilities

- **`Alliance/`**
  - `AllianceSelector`: TeleOp utility OpMode that toggles between Red and Blue alliance by creating or removing `/sdcard/FIRST/red.txt`.
  - `CheckAlliance`: Helper method (`CheckAlliance.isRed()`) for reading the active alliance in other OpModes.
- **`Gamepads/`**
  - `GamepadEx`: Wrapper around FTC `Gamepad` providing edge detection and cleaner state queries.
  - `GamepadKeys`: Button and axis enums for `GamepadEx`.
- **`MathUtils/`**
  - `MathUtil`: Robotics math helpers using Road Runner `Pose2d` and `Vector2d`.
- **`PID/`**
  - `PIDController`: Standard PID controller with integral clamping.
  - `PIDFController`: PID controller with constant feedforward (`kF`).
  - `PIDFFController`: PID controller with kinematic feedforward (`kV`, `kA`, `kS`).
  - `ControlType`: Enum specifying `POSITION` or `VELOCITY` control mode.
- **`Units/`**
  - `Unit`: Supported length units (`INCHES`, `CM`, `MM`, `FEET`, `METERS`).
  - `UnitConverter`: Conversion helper between length units.
- **`DebugUtils`**: Conditional telemetry helpers for Driver Station `Telemetry` and FTC Dashboard `TelemetryPacket`.
- **`PosSaver`**: Saves and loads robot pose (`x`, `y`, `z`) as JSON at `/sdcard/FIRST/pos.json` using Gson, allowing positions to persist between Autonomous and TeleOp.

## Dependencies

- FIRST Tech Challenge SDK (`com.qualcomm.robotcore`, `org.firstinspires.ftc.robotcore`)
- Gson (`com.google.gson`, bundled with the FTC SDK)
- [FTC Dashboard](https://github.com/acmerobotics/ftc-dashboard) (`TelemetryPacket` in `DebugUtils`)
- [Road Runner](https://github.com/acmerobotics/road-runner) (`Pose2d`, `Vector2d` in `MathUtil`)

## Usage

Copy `src/main/java/org/firstinspires/ftc/teamcode/TA2D2` into your FTC project's `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` directory.

## License

MIT License — see [LICENSE](LICENSE).
