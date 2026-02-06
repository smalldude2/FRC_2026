package frc.robot.subsystems.Shooter;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.Pair;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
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

public class ShooterSubsystem extends SubsystemBase {
  private final String SYSTEM_NAME = "FlywheelShooter";

  private final AngularVelocity SPEED_LOW = RPM.of(-500);
  private final AngularVelocity SPEED_MID = RPM.of(-1000);
  private final AngularVelocity SPEED_HIGH = RPM.of(-4000);

  private final int FLYWHEEL_CANBUS_ID = 9;
  private final int FOLLOW_FLYWHEEL_CANBUS_ID = 10;

  // Gearbox reduction stages are temporarily 1:1 until the gearbox is
  // implemented.
  private final double FLYWHEEL_GEAR_RATIO = 1;

  private final double FLYWHEEL_PID_KP = 1;
  private final double FLYWHEEL_PID_KI = 0.00003;
  private final double FLYWHEEL_PID_KD = 0.01;

  private final boolean FLYWHEEL_FOLLOW_INVERTED = true;

  private final AngularVelocity FLYWHEEL_MAX_ANGULAR_VELOCITY = RPM.of(6000);
  private final AngularAcceleration FLYWHEEL_MAX_ANGULAR_ACCELERATION = RPM.per(Second).of(6000);

  private final SparkMax flywheelMotor = new SparkMax(FLYWHEEL_CANBUS_ID, MotorType.kBrushless);

  private final SmartMotorControllerConfig flywheelMotorConfig =
      new SmartMotorControllerConfig(this)
          .withFollowers(
              Pair.of(
                  new SparkMax(FOLLOW_FLYWHEEL_CANBUS_ID, MotorType.kBrushless),
                  FLYWHEEL_FOLLOW_INVERTED))
          .withClosedLoopController(
              FLYWHEEL_PID_KD,
              FLYWHEEL_PID_KI,
              FLYWHEEL_PID_KP,
              FLYWHEEL_MAX_ANGULAR_VELOCITY,
              FLYWHEEL_MAX_ANGULAR_ACCELERATION) // I-zone
          .withGearing(
              new MechanismGearing(
                  GearBox.fromReductionStages(FLYWHEEL_GEAR_RATIO, FLYWHEEL_GEAR_RATIO)))
          .withIdleMode(MotorMode.COAST)
          .withTelemetry(SYSTEM_NAME, TelemetryVerbosity.HIGH)
          .withStatorCurrentLimit(Amps.of(50))
          .withMotorInverted(true)
          .withClosedLoopRampRate(Seconds.of(0.25))
          .withOpenLoopRampRate(Seconds.of(0.25))
          // .withFeedforward(new SimpleMotorFeedforward(0, 0, 0))
          .withControlMode(ControlMode.CLOSED_LOOP);

  private final SmartMotorController smartFlywheelMotor =
      new SparkWrapper(flywheelMotor, DCMotor.getNEO(1), flywheelMotorConfig);

  private final FlyWheelConfig flywheelMechanismConfig =
      new FlyWheelConfig(smartFlywheelMotor)
          // Diameter of the flywheel.
          .withDiameter(Inches.of(4))
          // Mass of the flywheel.
          .withMass(Pounds.of(1))
          .withTelemetry("ShooterMech", TelemetryVerbosity.HIGH);

  private final FlyWheel flywheelMechanism = new FlyWheel(flywheelMechanismConfig);
  private boolean flapDown = true;

  public ShooterSubsystem() {
    setName(SYSTEM_NAME);
  }

  /**
   * Command to disable the shooter flywheel mechanism.
   *
   * @return Command
   */
  public Command cmdDisableShooter() {
    return flywheelMechanism.set(0);
  }

  /**
   * Command to set the shooter flywheel mechanism velocity to SPEED_LOW
   *
   * @return Command
   */
  public Command cmdSetShooterSpeedLow() {
    return flywheelMechanism.setSpeed(SPEED_LOW);
  }

  /**
   * Command to set the shooter flywheel mechanism velocity to SPEED_MID
   *
   * @return Command
   */
  public Command cmdSetShooterSpeedMedium() {
    return flywheelMechanism.setSpeed(SPEED_MID);
  }

  /**
   * Command to set the shooter flywheel mechanism velocity to SPEED_HIGH
   *
   * @return Command
   */
  public Command cmdSetShooterSpeedHigh() {
    return flywheelMechanism.setSpeed(SPEED_HIGH);
  }

  @Override
  public void simulationPeriodic() {
    flywheelMechanism.simIterate();
  }

  @Override
  public void periodic() {
    flywheelMechanism.updateTelemetry();
    updateSmartDashboard();
  }

  private void updateSmartDashboard() {
    SmartDashboard.putNumber(getName() + " Velocity(s)", flywheelMechanism.getSpeed().in(RPM));
  }

  public void flapUp() {
    flapDown = false;
  }

  public void flapDown() {
    flapDown = true;
  }

  public void toggleFlap() {
    if (flapDown) {
      flapUp();
    } else {
      flapDown();
    }
  }
}
