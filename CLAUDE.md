# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

FRC Team 3205's 2026 robot code: WPILib 2026 Java command-based, AdvantageKit logging, CTRE Phoenix 6 swerve (TalonFX/Kraken + CANcoders + Pigeon 2), PhotonVision, Choreo autos, maple-sim physics. The README covers the team-facing procedures (scripted sim, camera calibration, match log review, auto start helper, drivetrain SysId) in detail.

## Working agreement

- Claude's work goes on the `Williams_Claude_Testing` branch, not `main`. William commits and pushes himself; don't commit or push unless asked.
- Push back (with data from sim runs or logs) on ideas that won't help, rather than implementing them because they were asked for.
- Sim results are not proof for the real robot: steering, CAN load, battery, USB logging and comms all behave differently there. Say what was verified in sim vs. on the robot.

## Commands

Git Bash needs `export JAVA_HOME=/c/Users/Public/wpilib/2026/jdk` first, and `MSYS_NO_PATHCONV=1` for any argument starting with `/` (log keys like `/SystemStats/...` otherwise get rewritten as file paths).

```
./gradlew build                     # compile + checks (there are no unit tests in this repo)
./gradlew compileJava               # fast compile check of robot code
./gradlew deploy                    # deploy to the roboRIO
./gradlew simulateJava              # sim with GUI
./gradlew simulateJava -PscriptedSim            # headless sim driven by utils/ScriptedSimDriver ("drive" script), writes logs/akit_*.wpilog, exits
./gradlew simulateJava -PscriptedSim=<script>   # other scripts: calibrate, autostart, pathcompare, sysid
./gradlew analyzeLog                            # analyze the newest .wpilog in logs/
./gradlew analyzeLog -Plog=<file or folder>     # a specific log (real or sim), or one-line summaries of a folder
./gradlew analyzeLog -Plog=<file> -Psysid       # fit drive/steer kS/kV/kA from a TESTING_SYSID log
./gradlew analyzeLog -Plist | -Pdump=key1,key2 -Pfrom=5 -Pto=8 -Pevery=5 | -Pexport=<dir> | -Pmatch
```

The scripted sim + `analyzeLog` pair is how changes are tested without the robot: run a script, then read the analyzer report (loop timing, swerve tracking, DIRECTION CHANGES steering response, pose estimation, auto path tracking, health). The PC sometimes freezes 400-600 ms in sim, so script steps and analyzer checks count robot loops instead of wall-clock time.

## Architecture

**Modes and toggles live in `Constants.java`.** `CURRENT_MODE` (REAL/SIM, from `RobotBase.isReal()`) picks IO implementations. `CURRENT_BUTTON_BINDINGS` picks the controller layout (COMPETITION, SHOWCASE, TESTING_*, TESTING_SYSID); the switch in `RobotContainer.configureButtonBindings` defines each. `INSTANTIATE_*` flags disable whole subsystems when hardware is missing. Check `CURRENT_BUTTON_BINDINGS` before deploying; it is often left on a testing layout.

**AdvantageKit IO pattern.** Each subsystem talks to hardware only through an `XxxIO` interface with `XxxIOReal`/`XxxIOSim` (or `ModuleIOTalonFXReal`/`ModuleIOTalonFXSim`) implementations; inputs are `@AutoLog`ged and outputs go through `Logger.recordOutput("outputs/...")`. Real logs write to the USB stick at `/U/logs` (`Robot.java` waits for the stick to mount at startup), sim logs to `logs/`.

**Drive / pose split.** `subsystems/drive` (Drive, Module, ModuleIOTalonFX*) only commands modules. `subsystems/poseEstimator` owns the gyro, odometry and vision and fuses them; `PhoenixOdometryThread` samples drive/turn/gyro signals at `ODOMETRY_FREQUENCY` and modules drain the queues each loop. `DriveConstants.java` is the single place for CAN IDs, inversions, encoder offsets, gains (with the SysId-measured values and the old ones commented), gear ratios, speed/accel limits and the CTRE `SwerveModuleConstants` factory. `DriveConstants.TURN_USE_MOTION_MAGIC` switches steering between Motion Magic Expo (uses the measured kS/kV/kA) and plain position control. Drive has a `DRIVE_MODE` state (DISABLED, VELOCITY for joystick driving, POSITION for Choreo/pose following, CHARACTERIZING/TURN_CHARACTERIZING for SysId) plus SysId routines for the drive and steering motors.

**Autos.** `utils/AutoGenerator` builds Choreo autos from `src/main/deploy/choreo/*.traj` (edited in the Choreo app via `paths.chor`) into the dashboard chooser, follows them with `Drive.runPositionChoreo`, and draws the selected auto while disabled. Autos start with `trajectory0.resetOdometry()`. `utils/AutoStartHelper` drives LEDs/dashboard to show whether the robot is placed at the selected auto's start (vision based); it was decided against having it move or re-seed the robot.

**Game mechanisms.** `subsystems/fuelIO` = intake (intake roller + pivot, REV SPARK MAX on CAN 50/51) and shooter (TalonFX shooter on 52/53, SPARK MAX kicker on 54), with `FuelConstants`, `ShootUtil`/`HubUtil` for shot and hub logic, and `FuelSim` for game-piece sim. `commands/CommandFactory` holds most composed commands (joystick drive variants, drive-and-intake/shoot, speed limits, the pre-match motor check); `DriveWithJoysticks` is the default drive command and switches `Constants.FieldConstants.Zones.TRENCH_ZONES` for trench alignment.

**Sim-only code must stay guarded.** `driveSimulation` (maple-sim) only exists in SIM; anything calling `setSimulationWorldPose`/`resetSimulation` on the real robot crashes on enable (it happened on 2026-12-01). Keep the `CURRENT_MODE == SIM` checks.

**Tools outside the robot code.** `src/tools/java/SimLogAnalyzer.java` is a separate Gradle source set (never deployed) behind `analyzeLog`. Its `CURRENT_DRIVE_GAINS`/`CURRENT_TURN_GAINS` must be kept in sync with DriveConstants. `wpilib_tool_customizations/elastic_layout.json` is the Elastic dashboard layout (tabs for teleop, autonomous, calibration, showcase, sim); keys it uses must match the `SmartDashboard`/NT paths in code.

## Hardware facts that affect code decisions

- Drivetrain is on the roboRIO CAN bus (no CANivore): odometry runs at 100 Hz, and the bus sits around 53% even when disabled. No CTRE device is Phoenix Pro licensed, so `FusedCANcoder` falls back to `RemoteCANcoder` and FOC/Pro features are unavailable.
- Units trap: drive gains are in motor rotations (no SensorToMechanismRatio; gear ratio 5.902777...), steering gains are in module rotations (fused/remote CANcoder, RotorToSensorRatio 18.75). Logs record wheel rad/s.
- CTRE `.hoot` logs land on the same USB stick; convert with owlet (AdvantageScope keeps copies in `%APPDATA%\AdvantageScope\owlet`). Without Pro, only some devices' signals export.
