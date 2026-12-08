/**
 * Based on https://github.com/Shenzhen-Robotics-Alliance/AdvantageKit-TalonSwerveTemplate-MapleSim-Enhanced/blob/ce187a9d0ac6341f361703cf2b24c2f41448e400/src/main/java/frc/robot/subsystems/drive/ModuleIOTalonFX.java
 */

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Amps;
import static frc.robot.utils.PhoenixUtil.tryUntilOk;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;

public abstract class ModuleIOTalonFX implements ModuleIO {
    protected final SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> constants;

    protected final TalonFX driveTalon;
    protected final TalonFX turnTalon;
    protected final CANcoder cancoder;

    // Voltage control only: no Talon is Phoenix Pro licensed, so FOC and torque-current control aren't available.
    // Phoenix turns EnableFOC on by default, so it's switched off explicitly.
    protected final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(false);
    protected final PositionVoltage positionVoltageRequest = new PositionVoltage(0.0).withEnableFOC(false);
    protected final VelocityVoltage velocityVoltageRequest = new VelocityVoltage(0.0).withEnableFOC(false);

    // Inputs from drive motor
    protected final StatusSignal<Angle> drivePosition;
    protected final StatusSignal<AngularVelocity> driveVelocity;
    protected final StatusSignal<Voltage> driveAppliedVolts;
    protected final StatusSignal<Current> driveCurrent;

    // Inputs from turn motor
    protected final StatusSignal<Angle> turnAbsolutePosition;
    protected final StatusSignal<AngularVelocity> turnVelocity;
    protected final StatusSignal<Voltage> turnAppliedVolts;
    protected final StatusSignal<Current> turnCurrent;
    protected final StatusSignal<Angle> turnMotorPosition; // the turn motor's own encoder, in module rotations

    // steering off the motor encoder (DriveConstants.TURN_USE_MOTOR_ENCODER) rather than the CANcoder
    protected final boolean usingMotorEncoder;
    private double lastTurnResyncTime = 0.0;
    private final Alert motorEncoderFallbackAlert = new Alert(
            "A steering module couldn't read its CANcoder at startup and is steering off the CANcoder (slower) instead of its motor encoder. See the console.",
            AlertType.kWarning);

    // Connection debouncers
    private final Debouncer driveConnectedDebounce = new Debouncer(0.5);
    private final Debouncer turnConnectedDebounce = new Debouncer(0.5);
    private final Debouncer turnEncoderConnectedDebounce = new Debouncer(0.5);

    protected ModuleIOTalonFX(
            SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> constants) {
        this.constants = constants;

        driveTalon = new TalonFX(constants.DriveMotorId, DriveConstants.CAN_BUS);
        turnTalon = new TalonFX(constants.SteerMotorId, DriveConstants.CAN_BUS);
        cancoder = new CANcoder(constants.EncoderId, DriveConstants.CAN_BUS);

        // Configure drive motor
        var driveConfig = constants.DriveMotorInitialConfigs;
        driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        driveConfig.Slot0 = constants.DriveMotorGains;
        driveConfig.CurrentLimits.StatorCurrentLimit = constants.SlipCurrent;
        driveConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        driveConfig.MotorOutput.Inverted = constants.DriveMotorInverted
                ? InvertedValue.Clockwise_Positive
                : InvertedValue.CounterClockwise_Positive;
        tryUntilOk(5, () -> driveTalon.getConfigurator().apply(driveConfig, 0.25));
        tryUntilOk(5, () -> driveTalon.setPosition(0.0, 0.25));

        // Configure CANCoder (before the turn motor, which may be started from its angle)
        CANcoderConfiguration cancoderConfig = constants.EncoderInitialConfigs;
        cancoderConfig.MagnetSensor.MagnetOffset = constants.EncoderOffset;
        cancoderConfig.MagnetSensor.SensorDirection = constants.EncoderInverted
                ? SensorDirectionValue.Clockwise_Positive
                : SensorDirectionValue.CounterClockwise_Positive;
        tryUntilOk(5, () -> cancoder.getConfigurator().apply(cancoderConfig, 0.25));
        turnAbsolutePosition = cancoder.getAbsolutePosition();

        // Configure turn motor
        var turnConfig = new TalonFXConfiguration();
        turnConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        // steering is plain PID, no feedforward (DriveConstants.startingTurnPID; tunable from the dashboard, see setTurnPID)
        double[] turnPID = DriveConstants.startingTurnPID();
        turnConfig.Slot0 = new Slot0Configs().withKP(turnPID[0]).withKI(turnPID[1]).withKD(turnPID[2]);

        // steering feedback: the motor's own encoder started from the CANcoder (DriveConstants.TURN_USE_MOTOR_ENCODER),
        // or the CANcoder itself over CAN. Needs a fresh CANcoder reading to start from; without one, use the CANcoder.
        double startAngleRotations = 0.0;
        boolean haveStartAngle = false;
        if (DriveConstants.TURN_USE_MOTOR_ENCODER) {
            haveStartAngle = turnAbsolutePosition.waitForUpdate(1.0).getStatus().isOK();
            startAngleRotations = turnAbsolutePosition.getValueAsDouble();
        }
        usingMotorEncoder = haveStartAngle;
        if (usingMotorEncoder) {
            turnConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RotorSensor;
            // positions in module rotations. The real gearing, not constants.SteerMotorGearRatio: in sim that's rewritten to
            // 16 while the physics still turns the motor 18.75 times per module turn (same value on the real robot)
            turnConfig.Feedback.SensorToMechanismRatio = DriveConstants.MODULE_TURN_GEAR_RATIO;
            turnConfig.Feedback.RotorToSensorRatio = 1.0;
        } else {
            if (DriveConstants.TURN_USE_MOTOR_ENCODER) {
                motorEncoderFallbackAlert.set(true);
                System.err.println("Steer motor " + constants.SteerMotorId + ": couldn't read CANcoder " + constants.EncoderId
                        + " at startup, steering off the CANcoder instead of the motor encoder");
            }
            turnConfig.Feedback.FeedbackRemoteSensorID = constants.EncoderId;
            turnConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder; // Fused/Sync need Pro
            turnConfig.Feedback.RotorToSensorRatio = constants.SteerMotorGearRatio;
        }
        turnConfig.ClosedLoopGeneral.ContinuousWrap = true;
        turnConfig.CurrentLimits.StatorCurrentLimit = DriveConstants.TURN_STATOR_CURRENT_LIMIT.in(Amps);
        turnConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        turnConfig.MotorOutput.Inverted = constants.SteerMotorInverted
                ? InvertedValue.Clockwise_Positive
                : InvertedValue.CounterClockwise_Positive;
        tryUntilOk(5, () -> turnTalon.getConfigurator().apply(turnConfig, 0.25));
        if (usingMotorEncoder) {
            final double startAngle = startAngleRotations;
            tryUntilOk(5, () -> turnTalon.setPosition(startAngle, 0.25));
        }

        // Create drive status signals
        drivePosition = driveTalon.getPosition();
        driveVelocity = driveTalon.getVelocity();
        driveAppliedVolts = driveTalon.getMotorVoltage();
        driveCurrent = driveTalon.getStatorCurrent();

        // Create turn status signals
        turnMotorPosition = turnTalon.getPosition();
        turnVelocity = turnTalon.getVelocity();
        turnAppliedVolts = turnTalon.getMotorVoltage();
        turnCurrent = turnTalon.getStatorCurrent();

        // Configure periodic frames
        BaseStatusSignal.setUpdateFrequencyForAll(DriveConstants.ODOMETRY_FREQUENCY, turnAbsolutePosition, drivePosition);
        BaseStatusSignal.setUpdateFrequencyForAll(
                50.0, driveVelocity, driveAppliedVolts, driveCurrent, turnVelocity, turnAppliedVolts, turnCurrent);
        if (usingMotorEncoder)
            turnMotorPosition.setUpdateFrequency(20.0); // only for the disagreement log and re-syncing while disabled
        ParentDevice.optimizeBusUtilizationForAll(driveTalon, turnTalon);
    }

    @Override
    public void updateInputs(ModuleIOInputs inputs) {
        // Refresh all signals
        var driveStatus = BaseStatusSignal.refreshAll(drivePosition, driveVelocity, driveAppliedVolts, driveCurrent);
        var turnStatus = BaseStatusSignal.refreshAll(turnVelocity, turnAppliedVolts, turnCurrent);
        var turnEncoderStatus = BaseStatusSignal.refreshAll(turnAbsolutePosition);

        // Update drive inputs
        inputs.driveConnected = driveConnectedDebounce.calculate(driveStatus.isOK());
        inputs.drivePositionRad =
                Units.rotationsToRadians(drivePosition.getValueAsDouble()) / constants.DriveMotorGearRatio;
        inputs.driveVelocityRadPerSec =
                Units.rotationsToRadians(driveVelocity.getValueAsDouble()) / constants.DriveMotorGearRatio;
        inputs.driveAppliedVolts = driveAppliedVolts.getValueAsDouble();
        inputs.driveCurrentAmps = driveCurrent.getValueAsDouble();

        // Update turn inputs
        inputs.turnConnected = turnConnectedDebounce.calculate(turnStatus.isOK());
        inputs.turnEncoderConnected = turnEncoderConnectedDebounce.calculate(turnEncoderStatus.isOK());
        inputs.turnAbsolutePosition = Rotation2d.fromRotations(turnAbsolutePosition.getValueAsDouble());
        inputs.turnVelocityRadPerSec = Units.rotationsToRadians(turnVelocity.getValueAsDouble());
        inputs.turnAppliedVolts = turnAppliedVolts.getValueAsDouble();
        inputs.turnCurrentAmps = turnCurrent.getValueAsDouble();

        if (usingMotorEncoder) {
            BaseStatusSignal.refreshAll(turnMotorPosition);
            // motor encoder angle minus CANcoder angle, in degrees: gear slack, or slip if it keeps growing
            double disagreementRotations = MathUtil.inputModulus(
                    turnMotorPosition.getValueAsDouble() - turnAbsolutePosition.getValueAsDouble(), -0.5, 0.5);
            inputs.turnEncoderDisagreementDeg = disagreementRotations * 360.0;

            // while disabled and the wheel is still, line the motor encoder back up with the CANcoder
            double now = Timer.getFPGATimestamp();
            if (DriverStation.isDisabled()
                    && now - lastTurnResyncTime > 2.0
                    && inputs.turnEncoderConnected
                    && Math.abs(turnVelocity.getValueAsDouble()) < 0.02
                    && Math.abs(inputs.turnEncoderDisagreementDeg) > 0.25) {
                turnTalon.setPosition(turnAbsolutePosition.getValueAsDouble(), 0.0);
                lastTurnResyncTime = now;
            }
        }
    }

    @Override
    public void setDriveOpenLoop(double output) {
        driveTalon.setControl(voltageRequest.withOutput(output));
    }

    @Override
    public void setTurnOpenLoop(double output) {
        turnTalon.setControl(voltageRequest.withOutput(output));
    }

    @Override
    public void setDriveVelocity(double wheelVelocityRadPerSec) {
        double motorVelocityRotPerSec =
                Units.radiansToRotations(wheelVelocityRadPerSec) * constants.DriveMotorGearRatio;
        driveTalon.setControl(velocityVoltageRequest.withVelocity(motorVelocityRotPerSec));
    }

    @Override
    public void setTurnPosition(Rotation2d rotation) {
        turnTalon.setControl(positionVoltageRequest.withPosition(rotation.getRotations()));
    }

    @Override
    public void setTurnPID(double kP, double kI, double kD) {
        // timeout 0: don't block the robot loop waiting for the Talon to acknowledge
        turnTalon.getConfigurator().apply(new Slot0Configs().withKP(kP).withKI(kI).withKD(kD), 0.0);
    }
}