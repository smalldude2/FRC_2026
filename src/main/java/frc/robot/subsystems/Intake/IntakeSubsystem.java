package frc.robot.subsystems.Intake;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;

import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.motorcontrol.Spark;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;
import yams.motorcontrollers.local.SparkWrapper;
import yams.gearing.GearBox;
import yams.gearing.MechanismGearing;
import yams.mechanisms.config.ArmConfig;
import yams.mechanisms.config.FlyWheelConfig;
import yams.mechanisms.config.PivotConfig;
import yams.mechanisms.positional.Arm;
import yams.mechanisms.positional.Pivot;
import yams.mechanisms.velocity.FlyWheel;
import yams.motorcontrollers.SmartMotorController;


public class IntakeSubsystem extends SubsystemBase {
    private final String SYSTEM_NAME = "Intake";

    private final double INTAKE_SPEED = .3; 
    private final double EJECT_SPEED = -.3; 

    private final double TILT_PID_KP = 0;
    private final double TILT_PID_KI = 0;
    private final double TILT_PID_KD = 0;

    private final double SPIN_PID_KP = 0;
    private final double SPIN_PID_KI = 0;
    private final double SPIN_PID_KD = 0;

    private final double TILT_GEAR_RATIO = 2.0;
    private final double SPIN_GEAR_RATIO = 2.0;

    private final int TILT_MOTOR_CANBUS_ID = 0;
    private final int SPIN_MOTOR_CANBUS_ID = 60;

    private final boolean TILT_MOTOR_INVERTED = false;
    private final boolean SPIN_MOTOR_INVERTED = false;

    private final AngularVelocity TILT_MAX_ANGULAR_VELOCITY = RPM.of(0);
    private final AngularAcceleration TILT_MAX_ANGULAR_ACCELERATION = RPM.per(Second).of(0);

    private final AngularVelocity SPIN_MAX_ANGULAR_VELOCITY = RPM.of(0);
    private final AngularAcceleration SPIN_MAX_ANGULAR_ACCELERATION = RPM.per(Second).of(0);

    private final Angle INTAKE_ZERO_ANGLE = Degrees.of(0);
    private final Angle INTAKE_ANGLE = Degrees.of(45);

    // private final SparkMax tiltMotor = new SparkMax(TILT_MOTOR_CANBUS_ID, MotorType.kBrushless);
    private final SparkFlex spinMotor = new SparkFlex(SPIN_MOTOR_CANBUS_ID, MotorType.kBrushless);

    // private final SmartMotorControllerConfig tiltMotorConfig = new SmartMotorControllerConfig(this)
    //     .withClosedLoopController(TILT_PID_KD, 
    //                               TILT_PID_KI,
    //                               TILT_PID_KP,
    //                               TILT_MAX_ANGULAR_VELOCITY,
    //                               TILT_MAX_ANGULAR_ACCELERATION) // I-zone
    //     .withTelemetry(TelemetryVerbosity.HIGH)
    //     .withIdleMode(MotorMode.BRAKE)
    //     .withMotorInverted(TILT_MOTOR_INVERTED)
    //     .withStatorCurrentLimit(Amps.of(40))
    //     .withClosedLoopRampRate(Seconds.of(0.25))
    //     .withOpenLoopRampRate(Seconds.of(0.25))
    //     .withGearing(new MechanismGearing(GearBox.fromReductionStages(TILT_GEAR_RATIO, TILT_GEAR_RATIO)))
    //     .withControlMode(ControlMode.CLOSED_LOOP);
    
    private final SmartMotorControllerConfig spinMotorConfig = new SmartMotorControllerConfig(this)
        .withClosedLoopController(SPIN_PID_KP, 
                                  SPIN_PID_KI,
                                  SPIN_PID_KD,
                                  SPIN_MAX_ANGULAR_VELOCITY,
                                  SPIN_MAX_ANGULAR_ACCELERATION) // I-zone
        .withTelemetry(SYSTEM_NAME, TelemetryVerbosity.HIGH)
        .withIdleMode(MotorMode.COAST)
        .withMotorInverted(SPIN_MOTOR_INVERTED)
        .withStatorCurrentLimit(Amps.of(40))
        .withClosedLoopRampRate(Seconds.of(0.25))
        .withOpenLoopRampRate(Seconds.of(0.25))
        .withGearing(new MechanismGearing(GearBox.fromReductionStages(SPIN_GEAR_RATIO, SPIN_GEAR_RATIO)))
        .withControlMode(ControlMode.CLOSED_LOOP);
        
    private final SmartMotorController spinMotorController = new SparkWrapper(spinMotor, DCMotor.getNeoVortex(1), spinMotorConfig);
    // private final SmartMotorController tiltMotorController = new SparkWrapper(tiltMotor, DCMotor.getNEO(1), tiltMotorConfig);

    // private final PivotConfig tiltMechanismConfig = 
    //   new PivotConfig(tiltMotorController)
    //     .withHardLimit(Degrees.of(180), Degrees.of(-45))
    //     .withStartingPosition(Degrees.of(180))
    //     .withTelemetry(SYSTEM_NAME + "TiltMech", TelemetryVerbosity.HIGH);

    private final FlyWheelConfig spinMechanismConfig = 
      new FlyWheelConfig(spinMotorController)
        .withMass(Pounds.of(2))
        .withDiameter(Inches.of(1.5))
        .withTelemetry(SYSTEM_NAME + "SpinMech", TelemetryVerbosity.HIGH);

    // private final Pivot tiltMechanism = new Pivot(tiltMechanismConfig);
    private final FlyWheel spinMechanism = new FlyWheel(spinMechanismConfig);

    public IntakeSubsystem() {
        setName(SYSTEM_NAME);
    }

    public Command cmdIntake() { 
        return spinMechanism.set(INTAKE_SPEED); 
    }

    public Command cmdEject() { 
        return spinMechanism.set(EJECT_SPEED); 
    }

    public Command cmdStopSpin() { 
        return spinMechanism.set(0); 
    }

    // public Command cmdTilt() {
    //     return tiltMechanism.setAngle(INTAKE_ANGLE);
    // }

    // public Command cmdZero() {
    //     return tiltMechanism.setAngle(INTAKE_ZERO_ANGLE);
    // }

    @Override
    public void simulationPeriodic() {
        spinMechanism.simIterate();
    }

    @Override
    public void periodic() {
        spinMechanism.updateTelemetry();
    }
}
