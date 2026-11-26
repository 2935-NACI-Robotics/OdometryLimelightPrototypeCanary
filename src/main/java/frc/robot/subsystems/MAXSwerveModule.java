
package frc.robot.subsystems;

import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;

import frc.robot.Configs;
import frc.robot.Constants.ModuleConstants;

public class MAXSwerveModule {

    // Drive and turning motors
    private final TalonFX m_drivingKraken;
    private final SparkMax m_turningSpark;

    // Encoders
    private final AbsoluteEncoder m_turningEncoder;

    // Motor controllers
    private final SparkClosedLoopController m_turningClosedLoopController;
    private final VelocityVoltage m_drivingVelocityRequest;

    // Chassis angular offset
    private final double m_chassisAngularOffset;

    // Store the desired module state
    private SwerveModuleState m_desiredState =
        new SwerveModuleState(0.0, new Rotation2d());

    /**
     * Constructs a MAXSwerveModule.
     *
     * @param drivingCANId Drive TalonFX CAN ID.
     * @param turningCANId Turning SparkMax CAN ID.
     * @param chassisAngularOffset Module angular offset.
     */
    public MAXSwerveModule(
            int drivingCANId,
            int turningCANId,
            double chassisAngularOffset) {

        // Initialize drive motor
        m_drivingKraken = new TalonFX(drivingCANId);

        m_drivingKraken.getConfigurator().apply(
            Configs.MAXSwerveModule.drivingConfig
        );

        // Initialize drive velocity request
        m_drivingVelocityRequest = new VelocityVoltage(0).withSlot(0);

        // Initialize turning motor
        m_turningSpark = new SparkMax(
            turningCANId,
            MotorType.kBrushless
        );

        // Initialize absolute encoder
        m_turningEncoder = m_turningSpark.getAbsoluteEncoder();

        // Initialize turning controller
        m_turningClosedLoopController =
            m_turningSpark.getClosedLoopController();

        // Configure turning SparkMax
        m_turningSpark.configure(
            Configs.MAXSwerveModule.turningConfig,
            ResetMode.kResetSafeParameters,
            PersistMode.kPersistParameters
        );

        // Store chassis angular offset
        m_chassisAngularOffset = chassisAngularOffset;

        // Initialize desired angle using absolute encoder
        m_desiredState.angle =
            new Rotation2d(m_turningEncoder.getPosition());

        // Reset drive encoder position
        m_drivingKraken.setPosition(0);
    }

    /**
     * Returns the current state of the module.
     *
     * @return Current wheel speed and steering angle.
     */
    public SwerveModuleState getState() {

        // Read drive motor velocity in wheel rotations per second
        double velocityWheelRPS =
            m_drivingKraken.getVelocity().getValueAsDouble();

        // Convert wheel rotations per second into meters per second
        // Preserve the existing drive encoder sign convention
        double velocityMetersPerSec =
            -velocityWheelRPS * ModuleConstants.kWheelCircumferenceMeters;

        // Read steering angle and remove chassis angular offset
        Rotation2d currentAngle =
            new Rotation2d(
                m_turningEncoder.getPosition() - m_chassisAngularOffset
            );

        return new SwerveModuleState(
            velocityMetersPerSec,
            currentAngle
        );
    }

    /**
     * Returns the current position of the module.
     *
     * @return Current wheel distance and steering angle.
     */
    public SwerveModulePosition getPosition() {

        // Read drive motor position in wheel rotations
        double positionWheelRotations =
            m_drivingKraken.getPosition().getValueAsDouble();

        // Convert wheel rotations into meters
        double positionMeters =
            -positionWheelRotations * ModuleConstants.kWheelCircumferenceMeters;

        // Read steering angle and remove chassis angular offset
        Rotation2d currentAngle =
            new Rotation2d(
                m_turningEncoder.getPosition() - m_chassisAngularOffset
            );

        return new SwerveModulePosition(
            positionMeters,
            currentAngle
        );
    }

    /**
     * Sets the desired state for the module.
     *
     * @param desiredState Desired wheel speed and steering angle.
     */
    public void setDesiredState(SwerveModuleState desiredState) {

        // Create a separate state so the original is not modified
        SwerveModuleState correctedDesiredState =
            new SwerveModuleState(
                desiredState.speedMetersPerSecond,
                desiredState.angle.plus(
                    Rotation2d.fromRadians(m_chassisAngularOffset)
                )
            );

        // Get current steering encoder angle
        Rotation2d encoderRotation =
            new Rotation2d(m_turningEncoder.getPosition());

        // Optimize steering angle to minimize rotation
        correctedDesiredState.optimize(encoderRotation);

        // Apply cosine compensation
        correctedDesiredState.cosineScale(encoderRotation);

        // Convert desired speed from meters per second
        // into wheel rotations per second
        double targetVelocityWheelRPS =
            correctedDesiredState.speedMetersPerSecond /
            ModuleConstants.kWheelCircumferenceMeters;

        // Command drive motor using CTRE VelocityVoltage
        m_drivingKraken.setControl(
            m_drivingVelocityRequest.withVelocity(targetVelocityWheelRPS)
        );

        // Command steering motor using REV onboard PID
        m_turningClosedLoopController.setSetpoint(
            correctedDesiredState.angle.getRadians(),
            ControlType.kPosition
        );

        // Store the original desired state
        m_desiredState = desiredState;
    }

    /**
     * Returns the desired state of the module.
     */
    public SwerveModuleState getDesiredState() {
        return m_desiredState;
    }

    /**
     * Stops both motors.
     */
    public void stop() {
        m_drivingKraken.stopMotor();
        m_turningSpark.stopMotor();
    }

    /**
     * Resets the drive encoder.
     */
    public void resetEncoders() {
        m_drivingKraken.setPosition(0);
    }
}
