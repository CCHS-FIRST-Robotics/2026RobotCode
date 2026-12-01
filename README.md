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

## Drivetrain SysId (measuring the drive and steering motors)
SysId measures how the motors actually respond (kS = friction, kV = voltage per speed, kA = voltage per acceleration), so the control code can be based on measured numbers instead of guesses. Redo it after anything that changes how the drivetrain moves: new motors, regreasing, new wheels, a big weight change. The whole session takes about 10 minutes.

### What you need
- The robot running code from the `Williams_Claude_Testing` branch (or wherever this README came from).
- A **fully charged** battery. A weak battery changes the results. Write down which battery you used.
-batt
- A USB stick in the roboRIO (that's where the log goes).
- About **6 m of clear, flat floor**, ideally the same kind of surface you compete on (carpet). The robot drives in a straight line forward and backward.
- Two people: one on the controller, one watching the robot with the driver station ready to **disable** (Enter key = disable, Space bar = emergency stop).

### 1. Switch the controller to SysId mode
1. In `src/main/java/frc/robot/Constants.java`, change
   `CURRENT_BUTTON_BINDINGS = BUTTON_BINDINGS.COMPETITION;` to
   `CURRENT_BUTTON_BINDINGS = BUTTON_BINDINGS.TESTING_SYSID;`
2. Deploy to the robot (WPILib: Deploy Robot Code).
3. Put the robot on the floor, pointed down the clear lane. All four wheels must be on the ground (not on blocks).
4. In the driver station, select **TeleOperated** and enable.

In this mode the joysticks still drive the robot normally, and the buttons below run the tests. **Each test only runs while you hold its button. Let go and it stops immediately.**

### 2. Drive motor tests (the robot drives in a straight line)
At the start of each test the wheels first turn to point straight ahead (about 1 s), then the test begins. Run them in this order so the robot comes back toward where it started:

| Step | Button | Test | How long to hold |
|---|---|---|---|
| 1 | **A** | slow ramp, forward | until it stops on its own (about 5 s), or let go if it's getting close to something |
| 2 | **B** | slow ramp, backward | about 5 s |
| 3 | **X** | sudden step, forward | 2 to 3 s is enough |
| 4 | **Y** | sudden step, backward | 2 to 3 s |

The robot speeds up the whole time during A and B, reaching about 1.8 m/s. If it's running out of room, just let go; a slightly shorter test is still fine. If you need to reposition the robot between tests, drive it with the joysticks.

### 3. Steering motor tests (the wheels spin in place, the robot doesn't go anywhere)
| Step | Button | Test | How long to hold |
|---|---|---|---|
| 5 | **Left bumper** | slow ramp, one direction | until it stops on its own (about 6 s) |
| 6 | **Right bumper** | slow ramp, other direction | about 6 s |
| 7 | **Left trigger** | sudden step, one direction | about 2 s |
| 8 | **Right trigger** | sudden step, other direction | about 2 s |

### 4. Disable and get the log
1. **Disable** the robot, wait a few seconds (so the log finishes writing), then power off.
2. Copy the log off the USB stick (or AdvantageScope: File > Download Logs). It's the newest `.wpilog`, named with the date and time.
3. Note anything unusual: a test you cut short, a wheel that sounded wrong, which battery.

### 5. Put the controller back to normal
Change `CURRENT_BUTTON_BINDINGS` back to `BUTTON_BINDINGS.COMPETITION` and deploy, so nobody drives a match in SysId mode.

### 6. Get the numbers
```
./gradlew analyzeLog -Plog=path/to/that.wpilog -Psysid
```
It prints kS / kV / kA for each module, separately for the drive motors and the steering motors, next to the current values, with a line to paste into `DriveConstants.java`.
- The four modules should agree within about 10%. One that's far off (especially a higher kS, which is friction) points to a mechanical problem in that module: a dragging bearing, too much grease, a rubbing gear.
- **R^2** should be close to 1 (0.99 or better). Much lower means the test data was messy (a bumped robot, a test cut very short).
- Drive values can be pasted in directly. For steering, kV and kA only do anything once steering uses Motion Magic (with plain position control only kS takes effect), so steering gains are the next step after this.

You can also load the same log in WPILib's SysId app: it reads the `SysIdTestState` (drive) and `SysIdTurnTestState` (steering) entries. `./gradlew simulateJava -PscriptedSim=sysid` runs the whole session on the sim robot, if you want to see what it looks like first.

Every `analyzeLog` report also has a **DIRECTION CHANGES** section: how long the wheels take to turn to a new direction, and how far the robot drifts the wrong way meanwhile. Use it to compare before and after steering changes. (11/24/26 drivetrain session, old gains: wheels within 5 deg after a median 340 ms; 72 drift episodes, typically 3.9 cm.)
