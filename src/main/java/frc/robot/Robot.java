/**
 * Based on WPILib Command Robot Template
 */

package frc.robot;

import edu.wpi.first.wpilibj2.command.*;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Threads;
import edu.wpi.first.wpilibj.Timer;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.littletonrobotics.junction.*;
import org.littletonrobotics.junction.wpilog.*;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import frc.robot.utils.ScriptedSimDriver;

public class Robot extends LoggedRobot {
    private Command autonomousCommand;
    private RobotContainer robotContainer;
    private ScriptedSimDriver scriptedSimDriver; // only created with ./gradlew simulateJava -PscriptedSim

    private static final double USB_WAIT_SECONDS = 15;
    private final Alert noUsbStickAlert = new Alert("No USB stick found: this session probably isn't being logged. Plug one in and restart robot code.", AlertType.kError);

    // true once a USB drive is mounted (the roboRIO mounts it at /U). Checks the kernel's mount list rather than whether
    // /U/logs exists, because a folder made there while nothing was mounted would fool that check.
    private static boolean waitForUsbStick(double timeoutSeconds) {
        double start = Timer.getFPGATimestamp();
        while (true) {
            try {
                if (Files.readAllLines(Path.of("/proc/mounts")).stream().anyMatch(line -> line.startsWith("/dev/sd"))) {
                    if (Timer.getFPGATimestamp() - start > 0.1) {
                        System.out.printf("[Robot] USB stick mounted after waiting %.1f s%n", Timer.getFPGATimestamp() - start);
                    }
                    return true;
                }
            } catch (IOException e) {
                return true; // can't tell; fall back to AdvantageKit's normal behavior
            }
            if (Timer.getFPGATimestamp() - start > timeoutSeconds) {
                return false;
            }
            Timer.delay(0.1);
        }
    }

    public Robot() {
        Logger.recordMetadata("ProjectName", "2026RobotCode");

        // set up data receivers for advantagekit
        switch (Constants.CURRENT_MODE) {
            case REAL: // log to a USB stick ("/U/logs")
                // AdvantageKit picks the log file once, right now. Right after power-on the stick may not be mounted yet
                // (slower when it wasn't ejected cleanly last time), and then the log silently never reaches it
                // (2026-12-01: two sessions had CTRE .hoot logs on the stick but no .wpilog). So wait for it.
                if (!waitForUsbStick(USB_WAIT_SECONDS)) {
                    noUsbStickAlert.set(true);
                    System.err.println("[Robot] No USB stick mounted after " + USB_WAIT_SECONDS + " s: this session's log will probably be lost");
                }
                Logger.addDataReceiver(new WPILOGWriter()); // still try, in case the mount check is wrong
                Logger.addDataReceiver(new NT4Publisher());
                break;
            case SIM: // log to NetworkTables and to a .wpilog file ("logs/" folder, open it in AdvantageScope or run ./gradlew analyzeSimLog)
                Logger.addDataReceiver(new WPILOGWriter());
                Logger.addDataReceiver(new NT4Publisher());
                break;
            case REPLAY: // set up replay source
                setUseTiming(false); 
                String logPath = LogFileUtil.findReplayLog();
                Logger.setReplaySource(new WPILOGReader(logPath));
                Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
                break;
        }

        Logger.start();

        robotContainer = new RobotContainer();

        if (Constants.CURRENT_MODE == Constants.ROBOT_MODE.SIM && ScriptedSimDriver.isRequested()) {
            scriptedSimDriver = new ScriptedSimDriver(Constants.CONTROLLER_PORT, robotContainer);
        }
    }

    @Override
    public void robotPeriodic() {
        Threads.setCurrentThreadPriority(true, 99); // switch thread to high priority to improve loop timing
        CommandScheduler.getInstance().run();
        Threads.setCurrentThreadPriority(false, 10); // return to normal thread priority

        robotContainer.updateDriverInfo();
    }

    @Override
    public void disabledInit() {
        if (Constants.CURRENT_MODE == Constants.ROBOT_MODE.SIM) {
            robotContainer.resetSimulation();
        }
    }

    @Override
    public void disabledPeriodic() {
        robotContainer.updateSelectedAutoDrawing();
    }

    @Override
    public void disabledExit() {
        robotContainer.stopAutoStartHelper(); // hand the LEDs back to the rest of the code
    }

    @Override
    public void autonomousInit() {
        autonomousCommand = robotContainer.getAutonomousCommand();

        // schedule the auto command
        if (autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(autonomousCommand);
        }
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void teleopInit() {
        if (autonomousCommand != null) { // stops auto when teleop starts
            autonomousCommand.cancel();
        }

        robotContainer.resetSimulation();
    }

    @Override
    public void teleopPeriodic() {}

    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll(); // cancels all running commands when test starts
    }

    @Override
    public void testPeriodic() {}

    @Override
    public void simulationInit() {
        robotContainer.resetSimulation();
    }

    @Override
    public void simulationPeriodic() {
        robotContainer.updateSimulation();

        if (scriptedSimDriver != null) {
            scriptedSimDriver.periodic();
        }
    }
}