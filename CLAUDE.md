# Rebuilt Robot Codebase

## Critical Rule: Constants Are Auto-Generated

**NEVER edit `Constants.java` directly.** It is generated from the `.conf` (HOCON) files in `src/main/deploy/` by the Gradle build. How it works: `src/main/java/frc/utils/stormconfig/README.md`.

To add or change a constant:
1. Edit `config.conf` (defaults for every robot) or a robot file (`rebuilt.conf`; `rebuilt.sim.conf` for sim-only overrides, which can't add keys)
2. Run `./gradlew build` -- the `generateCode` task regenerates `Constants.java`, and config mistakes fail the build with file:line
3. The value decides the type: `true` boolean, `42` int, `42.0` double (a double needs the decimal point), `"text"` String, `{ _type = PidGains, kP = 1.0 }` PidGains

Example:
```hocon
Intake.myNewValue = 42.0
Intake.myToggle = true
Intake._tunables = ["myToggle"]   # dashboard-tunable, under Tunables/Intake/myToggle
```

After build, access via `Constants.Intake.myNewValue`. Tunables are methods: `Constants.Intake.myToggle()`; `Constants.Intake.TUNABLE.myToggle` is the `Tunable` to `set()`; `Constants.Intake.onTune(...)` reacts to dashboard changes.

## Architecture Overview

This is a WPILib command-based FRC robot project (Team 5422 - Stormgears).

### Config -> Constants Pipeline

```
config.conf + robot .conf files  -->  ConfigGenerator (Gradle task)  -->  Constants.java
```

- At startup `StormConfig` loads `config.conf` plus the robot's file, picked by MAC address (`stormconfig.robots` in `config.conf`), or by `robot = "file.conf"` in `/home/lvuser/.stormrc.conf`
- A section whose keys this robot doesn't all set throws `MissingConfigException` when first used
- Keys listed in a section's `_tunables` are editable from the dashboard; `TunableBackend.update()` runs in `robotPeriodic()`
- Dashboard buttons/values not backed by config use `TunableTable` (e.g. `ElasticMotorController`); same `Tunable`s and backend, so WPILib 2027 tunables replace only `TunableBackend`
- Code generator: `src/generate/java/frc/utils/generator/ConfigGenerator.java`; shared rules in `frc.utils.stormconfig`

### Subsystems (`frc.robot.subsystems`)

All subsystems extend `StormSubsystem` (which extends WPILib's `SubsystemBase`). StormSubsystem adds:
- Throttled `console()` logging (prints every N iterations to reduce spam)
- Automatic SmartDashboard registration

Key subsystems:
- **Intake** -- arm position (MotionMagic) + roller motor, state machine (UNKNOWN/HOMING/HOLD/PID_MOTION/SIMPLE_MOTION/IDLE/DIAGNOSTIC)
- **ShooterHopper** -- flywheel + fuel injector, supports VelocityVoltage and TorqueCurrentFOC
- **Climber** -- leader-follower motors with PositionTorqueCurrentFOC
- **Drive** -- selected at runtime by `DrivetrainFactory` based on `Constants.Drive.driveType` (AkitDrive, BasicSwerve, etc.)
- **VisionSubsystem** -- Limelight AprilTag detection, consumed-on-read measurements
- **Lights** -- addressable LEDs with dual left/right views

Subsystems use explicit `enum` state machines. Commands drive state transitions.

### Commands (`frc.robot.commands`)

All commands extend `StormCommand` (which extends WPILib's `Command`). StormCommand adds:
- Lifecycle logging with FPGA timestamps
- `safeAddRequirements()` -- null-checks subsystems before adding requirements

Commands are organized by subsystem:
- `commands/intake/` -- IntakeHome, IntakeGoToPosition, RunRoller, IntakeManual, DynamicRumble, SimpleRumble
- `commands/climber/` -- ClimberHome, ClimberSequence
- `commands/diagnostic/` -- SystemCheck, ShooterDiagnostic, IntakeDiagnostic
- Top-level: JoyStickDrive, ShootCommand, AutoShootCommand, AlignNarrow, DriveCommands

Pattern: create separate `Auto*` commands for autonomous-only behavior rather than adding auto modes to teleop commands. Do not add public `reset()` methods on subsystems.

### RobotContainer

`RobotContainer.java` wires everything together:
1. Creates subsystems conditionally based on `Constants.Toggles.*` flags
2. Sets default commands (e.g., JoyStickDrive)
3. Binds joystick buttons to commands in `configureBindings()`
4. Builds auto routines via `AutoCommandFactory`

### Motor Wrappers

- **StormTalon** (extends TalonFX) -- cached status signals, AdvantageKit logging, fluent builder (`.withName()`, `.withLoggingScale()`, `.withClosedLoopLogging()`)
- **StormSparkMax** -- similar wrapper for REV motors

### Logging

Uses AdvantageKit (`org.littletonrobotics.junction.Logger`):
- `Logger.recordOutput("key", value)` for custom telemetry
- StormTalon handles motor signal logging automatically in `periodic()`

### Build

```bash
./gradlew build          # Full build (generates constants, compiles, deploys)
./gradlew deploy         # Deploy to RoboRIO
./gradlew simulateJava   # Run in simulation
```
