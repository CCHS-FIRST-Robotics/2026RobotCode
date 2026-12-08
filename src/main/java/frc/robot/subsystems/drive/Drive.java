/**
 * Original code
 */

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.wpilibj2.command.*;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.*;
import edu.wpi.first.math.kinematics.*;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.units.measure.*;
import choreo.trajectory.SwerveSample;
import org.littletonrobotics.junction.*;
import frc.robot.subsystems.poseEstimator.*;
import frc.robot.Constants;

public class Drive extends SubsystemBase {    
    private enum DRIVE_MODE {
        DISABLED,
        CHARACTERIZING,
        TURN_CHARACTERIZING, // steering SysId: steering motors at a set voltage, drive motors off
        POSITION,
        VELOCITY
    };
    private DRIVE_MODE controlMode = DRIVE_MODE.DISABLED;
    
    private final Module[] modules = new Module[4]; // in order: FL, FR, BL, BR
    
    // ————— odometry ————— //

    private PoseEstimator poseEstimator;

    private double[] sampleTimestamps = new double[0];
    private int sampleCount = 0;
    private SwerveModulePosition[][] sampleModulePositions = new SwerveModulePosition[][] {
        new SwerveModulePosition[] {
            new SwerveModulePosition(), 
            new SwerveModulePosition(), 
            new SwerveModulePosition(), 
            new SwerveModulePosition()
        }
    };
    private SwerveModulePosition[][] sampleModuleDeltas = new SwerveModulePosition[][] {
        new SwerveModulePosition[] {
            new SwerveModulePosition(), 
            new SwerveModulePosition(), 
            new SwerveModulePosition(), 
            new SwerveModulePosition()
        }
    };
    private SwerveModulePosition[] lastModulePositions = new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
    };

    // ————— characterization control ————— //
    
    private Voltage[] characterizationVolts = {
        Volts.of(0), 
        Volts.of(0), 
        Volts.of(0), 
        Volts.of(0)
    };
    private Angle[] characterizationPositions = {
        Rotations.of(0), 
        Rotations.of(0), 
        Rotations.of(0), 
        Rotations.of(0)
    };

    // ————— position control ————— //

    private final PIDController xPIDPosition = new PIDController(2.5, 0, 0);
    private final PIDController yPIDPosition = new PIDController(2.5, 0, 0);
    private final PIDController thetaPIDPosition = new PIDController(4, 0, 0);

    private final PIDController xPIDChoreo = new PIDController(5, 0, 0);
    private final PIDController yPIDChoreo = new PIDController(5, 0, 0);
    private final PIDController thetaPIDChoreo = new PIDController(5, 0, 0);

    private Pose2d positionSetpoint = new Pose2d();
    private ChassisSpeeds velocitySetpoint = new ChassisSpeeds();

    boolean usingChoreo = false;

    // ————— velocity control ————— //

    private ChassisSpeeds speeds = new ChassisSpeeds();
    private ChassisSpeeds prevSpeeds = new ChassisSpeeds();
    private ChassisSpeeds speedsOutput = new ChassisSpeeds();

    // ————— steering PID (tunable live from the dashboard) ————— //

    private static final String STEERING_PID_KEY = "smartDashboard/steeringPID/";
    private double[] steeringPID = DriveConstants.startingTurnPID(); // kP, kI, kD currently on the turn motors

    public Drive(
        ModuleIO flModuleIO,
        ModuleIO frModuleIO,
        ModuleIO blModuleIO,
        ModuleIO brModuleIO
    ) {
        modules[0] = new Module(flModuleIO, 0, DriveConstants.SWERVE_MODULE_CONSTANTS[0]);
        modules[1] = new Module(frModuleIO, 1, DriveConstants.SWERVE_MODULE_CONSTANTS[1]);
        modules[2] = new Module(blModuleIO, 2, DriveConstants.SWERVE_MODULE_CONSTANTS[2]);
        modules[3] = new Module(brModuleIO, 3, DriveConstants.SWERVE_MODULE_CONSTANTS[3]);
        
        // allow position PID to turn in the most efficient direction
        thetaPIDPosition.enableContinuousInput(-Math.PI, Math.PI);
        thetaPIDChoreo.enableContinuousInput(-Math.PI, Math.PI);

        thetaPIDPosition.setTolerance(0.15);

        // allow PID to be tuned through elastic
        SmartDashboard.putData("smartDashboard/PID/drivePIDPosition/x", xPIDPosition);
        SmartDashboard.putData("smartDashboard/PID/drivePIDPosition/y", yPIDPosition);
        SmartDashboard.putData("smartDashboard/PID/drivePIDPosition/theta", thetaPIDPosition);
        SmartDashboard.putData("smartDashboard/PID/drivePIDChoreo/x", xPIDChoreo);
        SmartDashboard.putData("smartDashboard/PID/drivePIDChoreo/y", yPIDChoreo);
        SmartDashboard.putData("smartDashboard/PID/drivePIDChoreo/theta", thetaPIDChoreo);

        // steering PID: starts at DriveConstants.startingTurnPID(), edit the numbers in Elastic's "Steering PID" tab
        SmartDashboard.putNumber(STEERING_PID_KEY + "kP", steeringPID[0]);
        SmartDashboard.putNumber(STEERING_PID_KEY + "kI", steeringPID[1]);
        SmartDashboard.putNumber(STEERING_PID_KEY + "kD", steeringPID[2]);
        System.out.println("Steering PID starting values: kP " + steeringPID[0] + ", kI " + steeringPID[1] + ", kD " + steeringPID[2]);
    }

    /** Applies steering kP/kI/kD edited on the dashboard to all four turn motors and logs them. */
    private void updateSteeringPID() {
        double[] requested = {
            SmartDashboard.getNumber(STEERING_PID_KEY + "kP", steeringPID[0]),
            SmartDashboard.getNumber(STEERING_PID_KEY + "kI", steeringPID[1]),
            SmartDashboard.getNumber(STEERING_PID_KEY + "kD", steeringPID[2])
        };
        boolean changed = false;
        for (int i = 0; i < 3; i++) {
            if (!Double.isFinite(requested[i]) || requested[i] < 0) {
                // reject a bad entry and put the value in use back on the dashboard
                SmartDashboard.putNumber(STEERING_PID_KEY + new String[] {"kP", "kI", "kD"}[i], steeringPID[i]);
                requested[i] = steeringPID[i];
            }
            if (requested[i] != steeringPID[i]) changed = true;
        }
        if (changed) {
            System.out.println("Steering PID changed: kP " + steeringPID[0] + " -> " + requested[0]
                + ", kI " + steeringPID[1] + " -> " + requested[1] + ", kD " + steeringPID[2] + " -> " + requested[2]);
            steeringPID = requested;
            for (Module module : modules) module.setTurnPID(steeringPID[0], steeringPID[1], steeringPID[2]);
        }
        // logged every loop so the analyzer (and AdvantageScope) can see the gains in use at any time
        Logger.recordOutput("outputs/drive/steeringPID/kP", steeringPID[0]);
        Logger.recordOutput("outputs/drive/steeringPID/kI", steeringPID[1]);
        Logger.recordOutput("outputs/drive/steeringPID/kD", steeringPID[2]);
    }

    @Override
    public void periodic() {
        if (DriverStation.isDisabled()) {
            controlMode = DRIVE_MODE.DISABLED;
        }

        updateSteeringPID();

        // log the real module states and speeds
        SwerveModuleState[] moduleStatesOutput = getModuleStates();
        Logger.recordOutput("outputs/drive/moduleStatesOutput", moduleStatesOutput);
        speedsOutput = DriveConstants.KINEMATICS.toChassisSpeeds(moduleStatesOutput);
        Logger.recordOutput("outputs/drive/speedsOutput", speedsOutput);

        // run the selected control mode
        switch (controlMode) {
            case DISABLED:
                // set all module voltages to 0
                for (Module module : modules) {
                    module.stop();
                }
                Logger.recordOutput("outputs/drive/moduleStatesInput", new SwerveModuleState[] {});
                break;
            case CHARACTERIZING:
                for (int i = 0; i < 4; i++) {
                    modules[i].runCharacterization(characterizationVolts[i].in(Volts), new Rotation2d(characterizationPositions[i]));
                }
                Logger.recordOutput("outputs/drive/moduleStatesInput", new SwerveModuleState[] {});
                break;
            case TURN_CHARACTERIZING:
                for (int i = 0; i < 4; i++) {
                    modules[i].runTurnCharacterization(turnCharacterizationVolts);
                }
                Logger.recordOutput("outputs/drive/moduleStatesInput", new SwerveModuleState[] {});
                break;
            case POSITION:
                Logger.recordOutput("outputs/drive/targetPose", positionSetpoint);

                // get PID outputs (field relative)
                double xOutput;
                double yOutput;
                double thetaOutput;
                if (!usingChoreo) {
                    xOutput = xPIDPosition.calculate(poseEstimator.getPose().getX(), positionSetpoint.getX());
                    yOutput = yPIDPosition.calculate(poseEstimator.getPose().getY(), positionSetpoint.getY());
                    thetaOutput = thetaPIDPosition.calculate(poseEstimator.getPose().getRotation().getRadians(), positionSetpoint.getRotation().getRadians());
                } else {
                    xOutput = xPIDChoreo.calculate(poseEstimator.getPose().getX(), positionSetpoint.getX());
                    yOutput = yPIDChoreo.calculate(poseEstimator.getPose().getY(), positionSetpoint.getY());
                    thetaOutput = thetaPIDChoreo.calculate(poseEstimator.getPose().getRotation().getRadians(), positionSetpoint.getRotation().getRadians());
                }

                // create robot relative chassisspeeds object
                speeds = ChassisSpeeds.fromFieldRelativeSpeeds(
                    xOutput + velocitySetpoint.vxMetersPerSecond,
                    yOutput + velocitySetpoint.vyMetersPerSecond,
                    thetaOutput + velocitySetpoint.omegaRadiansPerSecond,
                    poseEstimator.getPose().getRotation()
                );
                // fallthrough to VELOCITY case; no break statement needed
            case VELOCITY: 
                if (!usingChoreo) { // don't limit velocity or acceleration if using choreo (limits should be configured in the auto path)
                    speeds = new ChassisSpeeds( // clamp velocities
                        MathUtil.clamp(speeds.vxMetersPerSecond, -DriveConstants.ALLOWED_LINEAR_SPEED.in(MetersPerSecond), DriveConstants.ALLOWED_LINEAR_SPEED.in(MetersPerSecond)), 
                        MathUtil.clamp(speeds.vyMetersPerSecond, -DriveConstants.ALLOWED_LINEAR_SPEED.in(MetersPerSecond), DriveConstants.ALLOWED_LINEAR_SPEED.in(MetersPerSecond)), 
                        MathUtil.clamp(speeds.omegaRadiansPerSecond, -DriveConstants.ALLOWED_ANGULAR_SPEED.in(RadiansPerSecond), DriveConstants.ALLOWED_ANGULAR_SPEED.in(RadiansPerSecond))
                    );

                    speeds = new ChassisSpeeds( // clamp accelerations
                        clampAcceleration(
                            speeds.vxMetersPerSecond, 
                            prevSpeeds.vxMetersPerSecond, 
                            DriveConstants.ALLOWED_LINEAR_ACCEL.in(MetersPerSecondPerSecond) * Constants.PERIOD
                        ),
                        clampAcceleration(
                            speeds.vyMetersPerSecond, 
                            prevSpeeds.vyMetersPerSecond, 
                            DriveConstants.ALLOWED_LINEAR_ACCEL.in(MetersPerSecondPerSecond) * Constants.PERIOD
                        ),
                        clampAcceleration(
                            speeds.omegaRadiansPerSecond, 
                            prevSpeeds.omegaRadiansPerSecond, 
                            DriveConstants.ALLOWED_ANGULAR_ACCEL.in(RadiansPerSecondPerSecond) * Constants.PERIOD
                        )
                    );
                }
                
                speeds = ChassisSpeeds.discretize(speeds, Constants.PERIOD); // explaination: https://www.chiefdelphi.com/t/whitepaper-swerve-drive-skew-and-second-order-kinematics/416964/30
                
                Logger.recordOutput("outputs/drive/speedsInput", speeds);
                prevSpeeds = speeds;

                // convert speeds to module states
                SwerveModuleState[] moduleStates = DriveConstants.KINEMATICS.toSwerveModuleStates(speeds);
                
                if (!usingChoreo) {
                    SwerveDriveKinematics.desaturateWheelSpeeds( // renormalize wheel speeds with the velocity limit
                        moduleStates, 
                        speeds, 
                        DriveConstants.ALLOWED_LINEAR_SPEED, 
                        DriveConstants.ALLOWED_LINEAR_SPEED, 
                        DriveConstants.ALLOWED_ANGULAR_SPEED
                    );
                } else {
                    SwerveDriveKinematics.desaturateWheelSpeeds( // renormalize wheel speeds without the velocity limit
                        moduleStates, 
                        speeds,
                        DriveConstants.MAX_THEORETICAL_LINEAR_SPEED, 
                        DriveConstants.MAX_THEORETICAL_LINEAR_SPEED, 
                        DriveConstants.MAX_THEORETICAL_ANGULAR_SPEED
                    );
                }

                // run modules
                for (int i = 0; i < 4; i++) {
                    modules[i].runSetpoint(moduleStates[i]);
                }
                Logger.recordOutput("outputs/drive/moduleStatesInput", moduleStates);
                break;
        }
    }

    // ————— run control mode ————— //

    public void stop() {
        controlMode = DRIVE_MODE.DISABLED;
    }

    public void runCharacterization(Voltage[] volts, Angle[] positions) {
        controlMode = DRIVE_MODE.CHARACTERIZING;
        characterizationVolts = volts;
        characterizationPositions = positions;
    }

    // ————— SysId (drive motor characterization) ————— //

    /*
     * Measures the drive motors' kS / kV / kA. Run with BUTTON_BINDINGS.TESTING_SYSID (hold a button; release to stop),
     * then: ./gradlew analyzeLog -Plog=<that log> -Psysid   (or load the log in WPILib's SysId app).
     * Ramp 1 V/s and a 4 V step, cut off after 4 s: quasistatic reaches ~4 V (~1.8 m/s, ~3.5 m), dynamic covers ~6 m,
     * so let go of the button early if you're running out of room. Wheels are pointed straight ahead first.
     */
    private final SysIdRoutine sysId = new SysIdRoutine(
        new SysIdRoutine.Config(
            Volts.per(Second).of(1),
            Volts.of(4),
            Seconds.of(4),
            state -> Logger.recordOutput("SysIdTestState", state.toString()) // the key/format WPILib's SysId app reads
        ),
        new SysIdRoutine.Mechanism(volts -> runDriveCharacterization(volts), null, this)
    );

    private void runDriveCharacterization(Voltage volts) {
        runCharacterization(
            new Voltage[] {volts, volts, volts, volts},
            new Angle[] {Rotations.of(0), Rotations.of(0), Rotations.of(0), Rotations.of(0)} // all wheels straight ahead
        );
    }

    // first 1 s: wheels turn to straight ahead with 0 V, so the turning doesn't end up in the data
    public Command getSysIdQuasistaticCommand(SysIdRoutine.Direction direction) {
        return run(() -> runDriveCharacterization(Volts.of(0))).withTimeout(1.0).andThen(sysId.quasistatic(direction));
    }

    public Command getSysIdDynamicCommand(SysIdRoutine.Direction direction) {
        return run(() -> runDriveCharacterization(Volts.of(0))).withTimeout(1.0).andThen(sysId.dynamic(direction));
    }

    /*
     * Steering SysId: measures the steering motors' kS / kV / kA. The drive motors stay off and every wheel spins in place
     * (the robot itself doesn't move), so it needs no room. Ramp 1 V/s up to 6 s, 4 V step. Gains come out in module
     * rotations, the units of DriveConstants' TURN_PIDF. Logged under its own state key so it isn't mixed up with the
     * drive tests: SysIdTurnTestState.
     */
    private double turnCharacterizationVolts = 0;

    private final SysIdRoutine turnSysId = new SysIdRoutine(
        new SysIdRoutine.Config(
            Volts.per(Second).of(1),
            Volts.of(4),
            Seconds.of(6),
            state -> Logger.recordOutput("SysIdTurnTestState", state.toString())
        ),
        new SysIdRoutine.Mechanism(volts -> runTurnCharacterization(volts.in(Volts)), null, this)
    );

    private void runTurnCharacterization(double volts) {
        controlMode = DRIVE_MODE.TURN_CHARACTERIZING;
        turnCharacterizationVolts = volts;
    }

    // first 0.5 s at 0 V so each test starts from a standstill
    public Command getSysIdTurnQuasistaticCommand(SysIdRoutine.Direction direction) {
        return run(() -> runTurnCharacterization(0)).withTimeout(0.5).andThen(turnSysId.quasistatic(direction));
    }

    public Command getSysIdTurnDynamicCommand(SysIdRoutine.Direction direction) {
        return run(() -> runTurnCharacterization(0)).withTimeout(0.5).andThen(turnSysId.dynamic(direction));
    }

    public void runPosition(Pose2d pose) {
        controlMode = DRIVE_MODE.POSITION;
        usingChoreo = false;
        positionSetpoint = pose;
        velocitySetpoint = new ChassisSpeeds();
    }

    public void runPositionChoreo(SwerveSample sample) {
        controlMode = DRIVE_MODE.POSITION;
        usingChoreo = true;
        positionSetpoint = sample.getPose();
        velocitySetpoint = sample.getChassisSpeeds();
        Logger.recordOutput("outputs/drive/pathPose", sample.getPose()); // the path's own pose (targetPose is also used by DriveWithPosition)
    }

    public void runVelocity(ChassisSpeeds speedsInput) {
        controlMode = DRIVE_MODE.VELOCITY;
        usingChoreo = false;
        speeds = speedsInput;
    }

    // ————— general public functions ————— //

    public PIDController getXPositionController() {
        return xPIDPosition;
    }

    public PIDController getYPositionController() {
        return yPIDPosition;
    }

    public PIDController getThetaPositionController() {
        return thetaPIDPosition;
    }

    @AutoLogOutput(key = "outputs/drive/atThetaSetpoint")
    public boolean atThetaSetpoint() { // used to tell if we're aimed at the right angle to shoot
        return thetaPIDPosition.atSetpoint();
    }
    
    public ChassisSpeeds getRobotRelativeSpeeds() {
        return speedsOutput;
    }

    public ChassisSpeeds getFieldRelativeSpeeds() {
        return ChassisSpeeds.fromRobotRelativeSpeeds(speedsOutput, poseEstimator.getPose().getRotation());
    }

    public SwerveModulePosition[] getModulePositions() {
        SwerveModulePosition[] positions = new SwerveModulePosition[4];
        for (int i = 0; i < 4; i++) {
            positions[i] = modules[i].getPosition();
        }
        return positions;
    }

    public SwerveModuleState[] getModuleStates() {
        SwerveModuleState[] moduleStates = new SwerveModuleState[4];
        for (int i = 0; i < 4; i++) {
            moduleStates[i] = modules[i].getState();
        }
        return moduleStates;
    }
    
    // ————— poseEstimator ————— //

    public void setPoseEstimator(PoseEstimator poseEstimator) {
        this.poseEstimator = poseEstimator;
    }

    // ————— odometry ————— //

    public void modulePeriodic() {
        for (Module module : modules) {
            module.periodic();
        }
    }

    public void updateModuleSamples() { // allows all data to get sampled together
        sampleTimestamps = modules[0].getOdometryTimestamps();
        sampleCount = sampleTimestamps.length;
        
        sampleModulePositions = new SwerveModulePosition[sampleCount][4];
        sampleModuleDeltas = new SwerveModulePosition[sampleCount][4];
        
        for (int i = 0; i < sampleCount; i++) {
            SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
            SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[4];
            for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
                // get module position
                modulePositions[moduleIndex] = modules[moduleIndex].getOdometryPositions()[i];
                
                // get module delta
                moduleDeltas[moduleIndex] = new SwerveModulePosition(
                    modulePositions[moduleIndex].distanceMeters - lastModulePositions[moduleIndex].distanceMeters,
                    modulePositions[moduleIndex].angle
                );
                
                // update last module position
                lastModulePositions[moduleIndex] = modulePositions[moduleIndex];
            }
            sampleModulePositions[i] = modulePositions;
            sampleModuleDeltas[i] = moduleDeltas;
        }
    }

    public int getSampleCount() {
        return sampleCount;
    }

    public double[] getSampleTimestamps() {
        return sampleTimestamps;
    }

    public SwerveModulePosition[][] getSampleModuleDeltas() {
        return sampleModuleDeltas;
    }

    public SwerveModulePosition[][] getSampleModulePositions() {
        return sampleModulePositions;
    }

    // ————— utils ————— //

    public void xLock() {
        runCharacterization(
            new Voltage[] {Volts.of(0), Volts.of(0), Volts.of(0), Volts.of(0)}, 
            new Angle[] {Rotations.of(0.125), Rotations.of(0.325), Rotations.of(0.325), Rotations.of(0.125)}
        );
    }

    public double clampAcceleration(double velocity, double prevVelocity, double maxAcceleration) {
        return MathUtil.clamp(velocity, prevVelocity - maxAcceleration, prevVelocity + maxAcceleration);
    }
}