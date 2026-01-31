package frc.robot.subsystems.Agitator;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import yams.gearing.GearBox;
import yams.gearing.MechanismGearing;
import yams.mechanisms.config.FlyWheelConfig;
import yams.mechanisms.velocity.FlyWheel;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;
import yams.motorcontrollers.local.SparkWrapper;

public class AgitatorSubsystem extends SubsystemBase {

    private final String SYSTEM_NAME = "Agitator";

    private final double AGITATOR_PID_KP = 0.0;
    private final double AGITATOR_PID_KI = 0.0;
    private final double AGITATOR_PID_KD = 0.0;

    private final int AGITATOR_MOTOR_CANBUS_ID = 20;
    private final boolean AGITATOR_MOTOR_INVERTED = false;
    private final double AGITATOR_GEAR_RATIO = 1.0;

    private final double AGITATOR_SPEED = .1;

    private final AngularVelocity AGITATOR_MAX_ANGULAR_VELOCITY = RPM.of(500);
    private final AngularAcceleration AGITATOR_MAX_ANGULAR_ACCELERATION = RPM.per(Second).of(100);

    private final SparkMax motor = new SparkMax(AGITATOR_MOTOR_CANBUS_ID, MotorType.kBrushless);

    private final SmartMotorControllerConfig agitatorMotorConfig = new SmartMotorControllerConfig(this)
        .withClosedLoopController(AGITATOR_PID_KD, 
                                  AGITATOR_PID_KI,
                                  AGITATOR_PID_KP,
                                  AGITATOR_MAX_ANGULAR_VELOCITY,
                                  AGITATOR_MAX_ANGULAR_ACCELERATION) // I-zone
        .withTelemetry(SYSTEM_NAME, TelemetryVerbosity.HIGH)
        .withIdleMode(MotorMode.COAST)
        .withStatorCurrentLimit(Amps.of(40))
        .withMotorInverted(AGITATOR_MOTOR_INVERTED)
        .withClosedLoopRampRate(Seconds.of(0.25))
        .withOpenLoopRampRate(Seconds.of(0.25))
        .withGearing(new MechanismGearing(GearBox.fromReductionStages(AGITATOR_GEAR_RATIO, AGITATOR_GEAR_RATIO)))
        .withControlMode(ControlMode.CLOSED_LOOP);

    private final SmartMotorController agitatorMotorController = new SparkWrapper(motor, null, agitatorMotorConfig);

    private final FlyWheelConfig agitatorMechanismConfig = 
      new FlyWheelConfig(agitatorMotorController)
        .withTelemetry(SYSTEM_NAME + "AgitatorMech", TelemetryVerbosity.HIGH);

    private final FlyWheel agitatorMechanism = new FlyWheel(agitatorMechanismConfig);

    public Command cmdAgitate() {
        return agitatorMechanism.set(AGITATOR_SPEED);
    }

    public Command cmdStopAgitate() {
        return agitatorMechanism.set(0);
    }
}
