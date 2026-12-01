# 2026RobotCode

## To do:
 - hehe, nothing
## Scripted sim testing
Runs the robot in sim with a scripted "driver" (auto, then a teleop sequence of driving, intaking, x-lock, shooting and unsticking), saves a `.wpilog`, and checks it for problems.

```
./gradlew simulateJava -PscriptedSim    # ~50 s, headless, writes logs/akit_*.wpilog
./gradlew analyzeSimLog                 # report on the newest log in logs/
```

- The script lives in `src/main/java/frc/robot/utils/ScriptedSimDriver.java`; it only runs with `-PscriptedSim`, never on the real robot. The auto it runs is whatever the AutoChooser defaults to.
- The analyzer lives in `src/tools/java/SimLogAnalyzer.java` (not deployed to the robot). Thresholds are at the top of the file.
- `./gradlew analyzeSimLog -Plog=logs/some.wpilog` analyzes a specific log (works on real robot logs too, minus the checks that need the sim's true pose).
- `./gradlew analyzeSimLog -Plist` lists every logged key; `-Pdump=key1,key2 -Pfrom=5 -Pto=8 -Pevery=5` prints values loop by loop. In Git Bash, set `MSYS_NO_PATHCONV=1` first so keys starting with `/` aren't mangled.
- Every sim run (scripted or not) now also writes a `.wpilog` to `logs/`, so you can open it in AdvantageScope afterwards.
- If Gradle can't find Java, set `JAVA_HOME` to WPILib's JDK (`C:\Users\Public\wpilib\2026\jdk`).

## Camera calibration (no tape measure for the cameras)
`CalibrateCameras` works out each camera's `robotToCameraTransforms` entry from what the camera sees. The only things you measure are where the robot is relative to one AprilTag and the tag's height.

1. Put the robot in front of a tag, facing it (or turned, for a rear camera), and measure the distance from the tag's face to the robot's **center**.
2. On the dashboard, under `cameraCalibration`, fill in the tag ID, that distance, any sideways offset or turn, and the tag center height (0 = use the official field layout height).
3. Press **Calibrate Cameras** (works while disabled) and keep the robot still for 4 s.
4. Each camera that saw the tag prints a `new Transform3d(...)` line to the console. Paste it into `VisionConstants.robotToCameraTransforms`. Results are also logged under `outputs/cameraCalibration/`, including a `cameraPose` you can view in AdvantageScope's 3D field.
5. Cameras facing different ways need separate runs: re-place the robot so the other camera sees a tag.

The tag doesn't have to be on a real field; any tag printed and taped to a wall works if you enter its height. `./gradlew simulateJava -PscriptedSim=calibrate` checks the math in sim: it should print values within about 0.5 in and 0.5 deg of the current `VisionConstants`.

## Match log review
The robot saves a `.wpilog` for every boot/match to the USB stick in the roboRIO (`/U/logs`). Copy them to your laptop (pull the USB stick, or use AdvantageScope: File > Download Logs), then:

```
./gradlew analyzeLog -Plog=path/to/logs/folder     # one line per match, with its problems
./gradlew analyzeLog -Plog=path/to/one.wpilog      # full report for one match
```

For real-robot logs it splits each log into disabled / auto / teleop and checks: alerts (e.g. disconnected motors) and when they happened, loop overruns, brownouts and battery sag, CAN bus errors and bus-off events, driver station comms drops, motor temperatures, stalled mechanisms (lots of current but not moving, i.e. a jam), swerve module tracking, odometry vs. vision drift and bad vision snaps, shooter spin-up and pivot settle times. Thresholds are at the top of `src/tools/java/SimLogAnalyzer.java`.

## Auto start position helper
While disabled, the robot compares where vision says it is to where the selected Choreo auto starts (Choreo autos reset odometry to the path start, so a robot placed off runs the whole auto off).
- **LEDs:** green = in position (within 5 cm / 2 deg), yellow = close (30 cm / 10 deg), red = far, normal rainbow = can't tell (no vision, or the auto doesn't start from a fixed spot, like BackUpAndShoot).
- **Dashboard** (Autonomous tab): `autoStart/Status` says how to move the robot, in the robot's own directions, e.g. "Move 12 cm forward, 3 cm left, turn 4 deg left (CCW)". The target spot is drawn on the field as `autoStart`.
- The LEDs go back to normal as soon as the robot is enabled.
- `./gradlew simulateJava -PscriptedSim=autostart` checks it in sim.
