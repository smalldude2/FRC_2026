package frc.robot.subsystems.Intake;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.utilities.Util;
import yams.gearing.GearBox;
import yams.gearing.MechanismGearing;
import yams.mechanisms.config.FlyWheelConfig;
import yams.mechanisms.config.PivotConfig;
import yams.mechanisms.positional.Pivot;
import yams.mechanisms.velocity.FlyWheel;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;
import yams.motorcontrollers.local.SparkWrapper;

public class IntakeSubsystem extends SubsystemBase {
  private final String SYSTEM_NAME = "Intake";

  private double tiltSetPointRotations = 0;

  private final double INTAKE_SPEED = -.3;
  private final double EJECT_SPEED = .3;
  private final double homingSpeed = -.2;
  private final double TEST_ROTATIONS = 1.0;

  private final double TILT_PID_KP = 10;
  private final double TILT_PID_KD = 5;
  private final double TILT_PID_KI = 0;
  // PID values are high because the motor's gear ratio is 100

  private final double SPIN_PID_KP = 0;
  private final double SPIN_PID_KI = 0;
  private final double SPIN_PID_KD = 0;

  private final double TILT_GEAR_RATIO = 100;
  private final double SPIN_GEAR_RATIO = 4.0;

  private final int TILT_MOTOR_CANBUS_ID = 32;
  private final int SPIN_MOTOR_CANBUS_ID = 31; // change later

  private final boolean TILT_MOTOR_INVERTED = false;
  private final boolean SPIN_MOTOR_INVERTED = false;

  private final AngularVelocity TILT_MAX_ANGULAR_VELOCITY = RPM.of(6000);
  private final AngularAcceleration TILT_MAX_ANGULAR_ACCELERATION = RPM.per(Second).of(6000);

  private final AngularVelocity SPIN_MAX_ANGULAR_VELOCITY = RPM.of(6000);
  private final AngularAcceleration SPIN_MAX_ANGULAR_ACCELERATION = RPM.per(Second).of(60);

  private final Angle INTAKE_ZERO_ANGLE = Degrees.of(0);
  private final Angle INTAKE_ANGLE = Degrees.of(45);

  private final SparkFlex tiltMotor = new SparkFlex(TILT_MOTOR_CANBUS_ID, MotorType.kBrushless);
  private final SparkFlex spinMotor = new SparkFlex(SPIN_MOTOR_CANBUS_ID, MotorType.kBrushless);

  private final SparkClosedLoopController pidController = tiltMotor.getClosedLoopController();
  private final RelativeEncoder encoder = tiltMotor.getEncoder();

  private enum State {
    IDLE,
    HOMING,
    HOMED
  };

  private State state = State.IDLE;
  private final SmartMotorControllerConfig tiltMotorConfig =
      new SmartMotorControllerConfig(this)
          .withClosedLoopController(
              TILT_PID_KP,
              TILT_PID_KI,
              TILT_PID_KD,
              TILT_MAX_ANGULAR_VELOCITY,
              TILT_MAX_ANGULAR_ACCELERATION) // I-zone
          .withTelemetry(TelemetryVerbosity.HIGH)
          .withIdleMode(MotorMode.BRAKE)
          .withMotorInverted(TILT_MOTOR_INVERTED)
          .withStatorCurrentLimit(Amps.of(40))
          .withClosedLoopRampRate(Seconds.of(0.25))
          .withOpenLoopRampRate(Seconds.of(0.25))
          .withGearing(new MechanismGearing(GearBox.fromReductionStages(TILT_GEAR_RATIO)))
          .withControlMode(ControlMode.CLOSED_LOOP);

  private final SmartMotorControllerConfig spinMotorConfig =
      new SmartMotorControllerConfig(this)
          .withClosedLoopController(
              SPIN_PID_KP,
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
          .withGearing(new MechanismGearing(GearBox.fromReductionStages(SPIN_GEAR_RATIO)))
          .withControlMode(ControlMode.CLOSED_LOOP);

  private final SmartMotorController spinMotorController =
      new SparkWrapper(spinMotor, DCMotor.getNeoVortex(1), spinMotorConfig);
  private final SmartMotorController tiltMotorController =
      new SparkWrapper(tiltMotor, DCMotor.getNEO(1), tiltMotorConfig);

  private final PivotConfig tiltMechanismConfig =
      new PivotConfig(tiltMotorController)
          .withHardLimit(Degrees.of(0), Degrees.of(720))
          .withStartingPosition(Degrees.of(0))
          .withMOI(Meters.of(0.25), Pounds.of(4));

  // .withTelemetry(SYSTEM_NAME + "TiltMech", TelemetryVerbosity.HIGH);

  private final FlyWheelConfig spinMechanismConfig =
      new FlyWheelConfig(spinMotorController)
          .withMass(Pounds.of(2))
          .withDiameter(Inches.of(1.5))
          .withTelemetry("IntakeSpinMech", TelemetryVerbosity.HIGH);

  private final Pivot tiltMechanism = new Pivot(tiltMechanismConfig);
  private final FlyWheel spinMechanism = new FlyWheel(spinMechanismConfig);

  public IntakeSubsystem() {
    setName(SYSTEM_NAME);
  }

  public void setPosition(double rotations) {
    tiltSetPointRotations = rotations;
    pidController.setSetpoint(rotations, SparkBase.ControlType.kPosition);
  }

  public void intakeOut() {
    Util.logf("intake out");
    setPosition(TEST_ROTATIONS);
  }

  public void intakeIn() {
    Util.logf("intake in");
    setPosition(-TEST_ROTATIONS);
  }

  public void intakeHome() {
    Util.logf("intake home");
    tiltSetPointRotations = 0;
    encoder.setPosition(0);
    tiltMotor.set(homingSpeed);
    state = State.HOMING;
  }

  public void turnTiltOff() {
    Util.logf("intake off");
    tiltMotor.set(0);
  }

  public void intakePower(double power) {
    Util.logf("intake power:%.2f", power);
    tiltMotor.set(power);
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

  // public Command cmdTilt(Angle angle) {
  //   return tiltMechanism.setAngle(angle);
  // }

  // public Command cmdZero() {
  //   Util.logf("cmdZero");
  //   return tiltMechanism.setAngle(INTAKE_ZERO_ANGLE);
  // }

  // SetAngle was giving errors and the motor kept oscillating
  // Needs to be retested to be fixed so the above two methods are commented out

  public Command cmdIntakeIn() {
    return Commands.run(() -> intakeIn());
  }

    public Command cmdIntakeOut() {
    return Commands.run(() -> intakeOut());
  }

  public Command cmdStopTilt() {
    return Commands.run(() -> turnTiltOff());
  }

  public Command resetEncoder() {
    return Commands.run(() -> encoder.setPosition(0));
  }

  @Override
  public void simulationPeriodic() {
    spinMechanism.simIterate();
    tiltMechanism.simIterate();
  }

  @Override
  public void periodic() {
    switch (state) {
      case IDLE:
        break;
      case HOMING:
        if (tiltMotor.getReverseLimitSwitch().isPressed()) {
          tiltMotor.stopMotor();
          Util.logf("Intake tilt has been homed");
          tiltMotor.getEncoder().setPosition(0);
          state = State.HOMED;
        }
        break;
      case HOMED:
        break;
    }
    // spinMechanism.updateTelemetry();
    SmartDashboard.putNumber("Tilt Encoder", tiltMotor.getEncoder().getPosition());
    SmartDashboard.putNumber("Tilt SP (rot)", tiltSetPointRotations);
    SmartDashboard.putBoolean("For Limit", tiltMotor.getForwardLimitSwitch().isPressed());
    SmartDashboard.putBoolean("Rev Limit", tiltMotor.getReverseLimitSwitch().isPressed());
    SmartDashboard.putString("State", state.toString());
  }
}
