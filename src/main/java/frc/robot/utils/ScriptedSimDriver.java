/**
 * Original code
 */

package frc.robot.utils;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.Constants;
import frc.robot.RobotContainer;
import frc.robot.commands.CalibrateCameras;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import org.littletonrobotics.junction.Logger;
import java.util.List;
import java.util.function.Consumer;

/**
 * Drives the robot in simulation from a fixed, timed script instead of a real controller,
 * so a full auto + teleop run can be done hands-off and the resulting log analyzed.
 *
 * Only runs when the sim is launched with: ./gradlew simulateJava -PscriptedSim
 * (that flag also turns off the sim GUI, whose driver station would fight this script for control).
 * When the script finishes, the logger is flushed and the program exits.
 *
 * The current step name is logged to "outputs/scriptedSim/step" so the analyzer can split the log by step.
 */
public class ScriptedSimDriver {
    private enum Mode {
        DISABLED,
        AUTO,
        TELEOP
    }

    private record Step(String name, double seconds, Mode mode, Consumer<XboxControllerSim> inputs, Runnable onStart) {
        Step(String name, double seconds, Mode mode, Consumer<XboxControllerSim> inputs) {
            this(name, seconds, mode, inputs, () -> {});
        }
    }

    private static final Consumer<XboxControllerSim> NO_INPUT = c -> {};

    // camera calibration check (-PscriptedSim=calibrate): places the robot in front of a field tag for each camera and runs
    // CalibrateCameras, which should print transforms matching VisionConstants.robotToCameraTransforms (the sim cameras use those)
    private static List<Step> calibrationScript(RobotContainer robotContainer) {
        return List.of(
            new Step("disabled (start)", 1, Mode.DISABLED, NO_INPUT),
            new Step("teleop idle", 1, Mode.TELEOP, NO_INPUT),
            // camera 1 faces forward: robot 2 m in front of tag 26 (blue hub face), facing it
            new Step("calibrate on tag 26 (front camera)", 5.5, Mode.TELEOP, NO_INPUT, () -> CommandScheduler.getInstance().schedule(
                robotContainer.getSimCalibrationTestCommand(26, CalibrateCameras.robotFacingTag(Meters.of(2), Meters.of(0), Degrees.of(0), Meters.of(0)))
            )),
            // camera 0 faces backward (yaw 200 deg): robot 2 m in front of tag 32 (blue alliance wall), turned so that camera faces the tag
            new Step("calibrate on tag 32 (rear camera)", 5.5, Mode.TELEOP, NO_INPUT, () -> CommandScheduler.getInstance().schedule(
                robotContainer.getSimCalibrationTestCommand(32, CalibrateCameras.robotFacingTag(Meters.of(2), Meters.of(0), Degrees.of(160), Meters.of(0)))
            )),
            new Step("disabled (end)", 1, Mode.DISABLED, NO_INPUT)
        );
    }

    // auto start helper check (-PscriptedSim=autostart): places the robot off, then exactly on, an auto's start and prints what the helper says
    private static List<Step> autoStartScript(RobotContainer robotContainer) {
        Runnable print = () -> System.out.println("[ScriptedSimDriver]   autoStart status: \""
            + SmartDashboard.getString("smartDashboard/autoStart/Status", "?") + "\", in position: "
            + SmartDashboard.getBoolean("smartDashboard/autoStart/In Position", false));
        return List.of(
            new Step("disabled (start)", 1, Mode.DISABLED, NO_INPUT),
            new Step("CenterFuelLeft, robot 20 cm back and 5 deg off", 4, Mode.DISABLED, NO_INPUT,
                () -> robotContainer.simPlaceAtAutoStart("CenterFuelLeft", new Transform2d(-0.20, 0, Rotation2d.fromDegrees(5)))),
            new Step("check", 0.1, Mode.DISABLED, NO_INPUT, print),
            new Step("CenterFuelLeft, robot 8 cm right", 4, Mode.DISABLED, NO_INPUT,
                () -> robotContainer.simPlaceAtAutoStart("CenterFuelLeft", new Transform2d(0, -0.08, new Rotation2d()))),
            new Step("check", 0.1, Mode.DISABLED, NO_INPUT, print),
            new Step("CenterFuelLeft, robot exactly on start", 4, Mode.DISABLED, NO_INPUT,
                () -> robotContainer.simPlaceAtAutoStart("CenterFuelLeft", new Transform2d())),
            new Step("check", 0.1, Mode.DISABLED, NO_INPUT, print),
            new Step("BackUpAndShoot selected", 1, Mode.DISABLED, NO_INPUT, () -> robotContainer.simSelectAuto("BackUpAndShoot")),
            new Step("check", 0.1, Mode.DISABLED, NO_INPUT, print),
            new Step("auto (should run normally)", 3, Mode.AUTO, NO_INPUT),
            new Step("disabled (end)", 1, Mode.DISABLED, NO_INPUT)
        );
    }

    // SysId check (-PscriptedSim=sysid): runs the TESTING_SYSID tests on the sim robot (drive: along +y in a clear lane of the blue
    // alliance zone; steering: wheels spin in place), then ./gradlew analyzeLog -Psysid should fit kS/kV/kA close to the sim's motor models
    private static List<Step> sysIdScript(RobotContainer robotContainer) {
        var drive = robotContainer.getDrive();
        return List.of(
            new Step("disabled (start)", 1, Mode.DISABLED, NO_INPUT),
            new Step("teleop idle", 0.5, Mode.TELEOP, NO_INPUT), // teleop start resets the sim robot, so place it after
            new Step("place", 0.5, Mode.TELEOP, NO_INPUT,
                () -> robotContainer.simPlaceRobot(new Pose2d(2.8, 1.5, Rotation2d.fromDegrees(90)))),
            new Step("quasistatic forward", 5.2, Mode.TELEOP, NO_INPUT,
                () -> CommandScheduler.getInstance().schedule(drive.getSysIdQuasistaticCommand(SysIdRoutine.Direction.kForward))),
            new Step("quasistatic reverse", 5.2, Mode.TELEOP, NO_INPUT,
                () -> CommandScheduler.getInstance().schedule(drive.getSysIdQuasistaticCommand(SysIdRoutine.Direction.kReverse))),
            new Step("dynamic forward", 3.2, Mode.TELEOP, NO_INPUT, // cut short (like letting go of the button) so it stays on the field
                () -> CommandScheduler.getInstance().schedule(drive.getSysIdDynamicCommand(SysIdRoutine.Direction.kForward).withTimeout(3.0))),
            new Step("dynamic reverse", 3.2, Mode.TELEOP, NO_INPUT,
                () -> CommandScheduler.getInstance().schedule(drive.getSysIdDynamicCommand(SysIdRoutine.Direction.kReverse).withTimeout(3.0))),
            // steering: the wheels spin in place
            new Step("steering quasistatic forward", 6.7, Mode.TELEOP, NO_INPUT,
                () -> CommandScheduler.getInstance().schedule(drive.getSysIdTurnQuasistaticCommand(SysIdRoutine.Direction.kForward))),
            new Step("steering quasistatic reverse", 6.7, Mode.TELEOP, NO_INPUT,
                () -> CommandScheduler.getInstance().schedule(drive.getSysIdTurnQuasistaticCommand(SysIdRoutine.Direction.kReverse))),
            new Step("steering dynamic forward", 2.7, Mode.TELEOP, NO_INPUT,
                () -> CommandScheduler.getInstance().schedule(drive.getSysIdTurnDynamicCommand(SysIdRoutine.Direction.kForward).withTimeout(2.5))),
            new Step("steering dynamic reverse", 2.7, Mode.TELEOP, NO_INPUT,
                () -> CommandScheduler.getInstance().schedule(drive.getSysIdTurnDynamicCommand(SysIdRoutine.Direction.kReverse).withTimeout(2.5))),
            new Step("disabled (end)", 1, Mode.DISABLED, NO_INPUT)
        );
    }

    // path following check (-PscriptedSim=pathcompare): runs several autos from exactly on their start, to compare how well the
    // robot follows different versions of the paths (e.g. regenerated with a different max torque in Choreo)
    private static List<Step> pathCompareScript(RobotContainer robotContainer) {
        List<Step> steps = new java.util.ArrayList<>();
        steps.add(new Step("disabled (start)", 1, Mode.DISABLED, NO_INPUT));
        for (String auto : List.of("BeMeanLeft", "RepeatingCenterFuelLeftCloser", "CenterFuelLeft")) {
            steps.add(new Step("place: " + auto, 3, Mode.DISABLED, NO_INPUT, () -> robotContainer.simPlaceAtAutoStart(auto, new Transform2d())));
            steps.add(new Step("auto: " + auto, 6, Mode.AUTO, NO_INPUT));
            steps.add(new Step("disabled", 0.5, Mode.DISABLED, NO_INPUT));
        }
        return steps;
    }

    // the drive script. pose is reset to (3, 3) facing +x (blue alliance) at the start of teleop, so all
    // teleop moves are kept inside the blue alliance zone, away from the hub and walls.
    // joystick reminders: leftY = -1 is forward (+x), leftX = -1 is left (+y), rightX = +1 spins clockwise
    private static final List<Step> DRIVE_SCRIPT = List.of(
        new Step("disabled (start)", 2, Mode.DISABLED, NO_INPUT),
        new Step("auto (selected routine)", 10, Mode.AUTO, NO_INPUT),
        new Step("disabled (after auto)", 2, Mode.DISABLED, NO_INPUT),

        // reversing steps are longer: the drive is current limited (~60 A), so a full reversal takes about 1 s
        new Step("teleop idle", 1, Mode.TELEOP, NO_INPUT),
        new Step("drive backward", 1, Mode.TELEOP, c -> c.setLeftY(1)),
        new Step("drive forward", 1.5, Mode.TELEOP, c -> c.setLeftY(-1)),
        new Step("strafe left", 1, Mode.TELEOP, c -> c.setLeftX(-1)),
        new Step("strafe right", 1.5, Mode.TELEOP, c -> c.setLeftX(1)),
        new Step("stop", 1.0, Mode.TELEOP, NO_INPUT), // braking from 2 m/s takes ~0.45 s; long enough that the check at the end sees the robot stopped
        new Step("spin in place", 2, Mode.TELEOP, c -> c.setRightX(1)),
        new Step("drive backward while turning", 2, Mode.TELEOP, c -> {
            c.setLeftY(0.5);
            c.setRightX(-0.5);
        }),
        new Step("settle", 1, Mode.TELEOP, NO_INPUT),

        // toggled twice so the pivot ends where it started (the auto's shoot command leaves it down, and the intake only runs when it's down)
        new Step("toggle pivot (1)", 0.25, Mode.TELEOP, c -> c.setLeftBumperButton(true)),
        new Step("wait for pivot (1)", 1.25, Mode.TELEOP, NO_INPUT),
        new Step("toggle pivot (2)", 0.25, Mode.TELEOP, c -> c.setLeftBumperButton(true)),
        new Step("wait for pivot (2)", 1.25, Mode.TELEOP, NO_INPUT),
        new Step("drive and intake", 3, Mode.TELEOP, c -> {
            c.setLeftTriggerAxis(1);
            c.setLeftY(-0.4);
        }),

        new Step("x-lock", 1.5, Mode.TELEOP, c -> c.setXButton(true)),
        new Step("drive and shoot (aim at hub)", 5, Mode.TELEOP, c -> c.setRightTriggerAxis(1)),
        new Step("let shooter spin down", 1.5, Mode.TELEOP, NO_INPUT),
        new Step("unstick", 2, Mode.TELEOP, c -> c.setPOV(180)),

        new Step("disabled (end)", 1, Mode.DISABLED, NO_INPUT)
    );

    private final XboxControllerSim controller;
    private final List<Step> SCRIPT;

    private int stepIndex = 0;
    private int stepLoops = -1; // loops run in the current step (-1 = script not started yet)

    public static boolean isRequested() {
        return System.getenv("SCRIPTED_SIM") != null;
    }

    public ScriptedSimDriver(int controllerPort, RobotContainer robotContainer) {
        controller = new XboxControllerSim(controllerPort); // also tells the sim an xbox controller is plugged in
        SCRIPT = switch (String.valueOf(System.getenv("SCRIPTED_SIM"))) {
            case "calibrate" -> calibrationScript(robotContainer);
            case "autostart" -> autoStartScript(robotContainer);
            case "pathcompare" -> pathCompareScript(robotContainer);
            case "sysid" -> sysIdScript(robotContainer);
            default -> DRIVE_SCRIPT;
        };

        DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();

        double total = SCRIPT.stream().mapToDouble(Step::seconds).sum();
        System.out.println("[ScriptedSimDriver] running " + SCRIPT.size() + " steps (" + total + " s)");
    }

    // call once per loop from simulationPeriodic
    public void periodic() {
        if (stepLoops < 0) {
            stepLoops = 0;
            printStep();
            SCRIPT.get(stepIndex).onStart().run();
        }

        // advance to the next step when the current one has run long enough. counted in robot loops (0.02 s of sim
        // physics each), not clock time: when the PC freezes, the sim's physics stops but the clock doesn't, so a
        // clock-timed step could lose half a second of driving
        stepLoops++;
        if (stepLoops * Constants.PERIOD > SCRIPT.get(stepIndex).seconds() + 1e-9) {
            stepIndex++;
            stepLoops = 1;

            if (stepIndex >= SCRIPT.size()) {
                finish();
                return;
            }
            printStep();
            SCRIPT.get(stepIndex).onStart().run();
        }

        Step step = SCRIPT.get(stepIndex);

        // inputs are fully rewritten every loop, so nothing carries over from the previous step
        clearInputs();
        step.inputs().accept(controller);
        controller.notifyNewData();

        DriverStationSim.setAutonomous(step.mode() == Mode.AUTO);
        DriverStationSim.setTest(false);
        DriverStationSim.setEnabled(step.mode() != Mode.DISABLED);
        DriverStationSim.notifyNewData();

        Logger.recordOutput("outputs/scriptedSim/step", step.name());
        Logger.recordOutput("outputs/scriptedSim/stepIndex", stepIndex);
    }

    private void clearInputs() {
        controller.setLeftX(0);
        controller.setLeftY(0);
        controller.setRightX(0);
        controller.setRightY(0);
        controller.setLeftTriggerAxis(0);
        controller.setRightTriggerAxis(0);
        controller.setAButton(false);
        controller.setBButton(false);
        controller.setXButton(false);
        controller.setYButton(false);
        controller.setLeftBumperButton(false);
        controller.setRightBumperButton(false);
        controller.setLeftStickButton(false);
        controller.setRightStickButton(false);
        controller.setBackButton(false);
        controller.setStartButton(false);
        controller.setPOV(-1);
    }

    private void printStep() {
        Step step = SCRIPT.get(stepIndex);
        System.out.println("[ScriptedSimDriver] step " + stepIndex + ": " + step.name() + " (" + step.mode() + ", " + step.seconds() + " s)");
    }

    private void finish() {
        System.out.println("[ScriptedSimDriver] script complete, flushing log and exiting");
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        Logger.end(); // flushes and closes the .wpilog
        System.exit(0);
    }
}
