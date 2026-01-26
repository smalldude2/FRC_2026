// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static frc.robot.utilities.Util.logf;

import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.DriveToNearestTag;
import frc.robot.commands.DriveToNearestTagV2;
import frc.robot.commands.DriveToTag;
import frc.robot.commands.DriveXMetersAtYDegrees;
import frc.robot.commands.MyDriveToPose;
import frc.robot.commands.ShowAllTags;
import frc.robot.subsystems.ExampleSubsystem;
import frc.robot.subsystems.PDH;
import frc.robot.commands.Autos;
import frc.robot.subsystems.Drive.DriveConstants;
import frc.robot.subsystems.Drive.SwerveSubsystem;
import frc.robot.subsystems.Shooter.ShooterSubsystem;
import frc.robot.subsystems.Vision.VisionSubsystem;
import swervelib.SwerveInputStream;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FileVersionException;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  private ShooterSubsystem shooterSubsystem;
  private final SwerveSubsystem drivebase = new SwerveSubsystem();
  private final ExampleSubsystem exampleSubsystem = new ExampleSubsystem();
  private final PDH pdh = new PDH();
  //private final VisionSubsystem m_visionSubsystem = new VisionSubsystem();

  private SendableChooser<Command> autoChooser = new SendableChooser<>();

  private final CommandXboxController m_driverController =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);

  public RobotContainer() {
    // shooterSubsystem = new ShooterSubsystem();
    configureAutoChooser();
    configureBindings();
    drivebase.setDefaultCommand(driveFieldOrienteCommand);
  }

  SwerveInputStream driveAngularVelocity = SwerveInputStream.of(drivebase.getSwerveDrive(),
      () -> m_driverController.getLeftY() * -1,
      () -> m_driverController.getLeftX() * -1)
      .withControllerRotationAxis(this::getDriveXInverted)
      .deadband(DriveConstants.DEADBAND)
      .scaleTranslation(0.8)
      .allianceRelativeControl(true);

  SwerveInputStream driveDirectAngle = driveAngularVelocity.copy().withControllerHeadingAxis(m_driverController::getRightX,
      (m_driverController::getRightY))
      .headingWhile(true);

  Command driveFieldOrienteCommand = drivebase.driveFieldOriented(driveDirectAngle);

  // Command driveFieldOrientedDirectAngle = drivebase.driveFieldOriented(driveDirectAngle);
  // Command driveFieldOrientedAngularVelocity = drivebase.driveFieldOriented(driveAngularVelocity);

  private void configureAutoChooser() {
    // Add options to the chooser
    autoChooser.setDefaultOption("Run TestAuto Path up then home", getAutonomousCommand("TestAuto", true));
    //autoChooser.addOption("Choero All Reefs Path", getAutonomousCommand("AllReef", false));
    //autoChooser.addOption("Path With Command", getAutonomousCommand("PathwithCommand", false));
    autoChooser.addOption("Around Reef With Command", getAutonomousCommand("Move Around Reef With Command", false));
    //autoChooser.addOption("Move to Tag 18", getAutonomousCommand("Move To Tag 18", false));
    autoChooser.addOption("Show All Tags", new ShowAllTags(drivebase));
    autoChooser.addOption("Drive to tag 22", new DriveToTag(drivebase, 22));
    autoChooser.addOption("Drive to nearest tag", new DriveToNearestTag(drivebase));
    autoChooser.addOption("Drive to nearest tag V2", new DriveToNearestTagV2(drivebase));
    autoChooser.addOption("Drive 1 meter at 45 deg", new DriveXMetersAtYDegrees(drivebase, 1, .25, 45));
    autoChooser.addOption("Drive 1 meter at 0 deg", new DriveXMetersAtYDegrees(drivebase, 1, .25, 0));
    autoChooser.addOption("Drive 1 meter at 90 deg", new DriveXMetersAtYDegrees(drivebase, 1, .25, 90));
    autoChooser.addOption("My PID base Drive 3,3,45", new MyDriveToPose(drivebase, new Pose2d(new Translation2d(3, 3), Rotation2d.fromDegrees(45))));
    autoChooser.addOption("Log Test", new InstantCommand(() -> logf("Test\n")));
    // Put the chooser on the dashboard so it appears as a dropdown
    SmartDashboard.putData("Auto Chooser", autoChooser);
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link
   * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for {@link
   * CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
   * PS4} controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
   * joysticks}.
   */
  private void configureBindings() {
    // Schedule `ExampleCommand` when `exampleCondition` changes to `true`
    //new Trigger(m_exampleSubsystem::exampleCondition)
      //  .onTrue(new ExampleCommand(m_exampleSubsystem));

    // Schedule `exampleMethodCommand` when the Xbox controller's B button is pressed,
    // cancelling on release.
    //m_driverController.b().whileTrue(m_exampleSubsystem.exampleMethodCommand());

 m_driverController.start().onTrue(Commands
          .runOnce(() -> drivebase.resetOdometry(new Pose2d(1.2, 1.2, new Rotation2d(Units.degreesToRadians(0)))))
          .andThen(myLogf("Reset Pose to 1.2,1.2,0")));

      m_driverController.back().onTrue((drivebase.driveToPose(
          new Pose2d(new Translation2d(1.2, 1.2), Rotation2d.fromDegrees(45)))));

      m_driverController.a().onTrue((Commands.runOnce(drivebase::zeroGyro)).andThen(myLogf("Reset Gyro")));

      m_driverController.b().whileTrue(Commands.runOnce(drivebase::lock,
          drivebase).repeatedly());

     // m_driverController.y().onTrue(getAutonomousCommand("AllReef", false));
      // povUp move to Tag 18 the back to 1.2,1.2
      m_driverController.povUp().onTrue(
          drivebase.driveToPose(
              new Pose2d(new Translation2d(2.97, 4.025), Rotation2d.fromDegrees(0)))
              .andThen(new WaitCommand(2))
              .andThen(drivebase.driveToPose(new Pose2d(new Translation2d(1.2, 1.2), Rotation2d.fromDegrees(45)))
                  .andThen(new InstantCommand(() -> logf("Translation to 1.2,1.2 complete")))));
      m_driverController.povRight().onTrue(new InstantCommand(() -> logf("%s", autoChooser.getSelected().getName())));
      m_driverController.povRight().onTrue(new InstantCommand(() -> autoChooser.getSelected().schedule()));
      // driverXbox.povDown().whileTrue(new DriveToAprilTag(drivebase, camera, 17));
      // driverXbox.povDown().whileTrue(
      // new DriveToTag(drivebase, 0));
      // new DriveToTag(drivebase, 0).andThen(new InstantCommand(() -> logf("Drive to
      // nearest tag complete"))));
      m_driverController.povDown()
          .onTrue(new MyDriveToPose(drivebase, new Pose2d(new Translation2d(2.97, 4.025), Rotation2d.fromDegrees(0))));
      m_driverController.povLeft().whileTrue(drivebase.driveToDistanceCommand(4, 5));
      m_driverController.leftBumper().whileTrue(myLogf("Turn to 45 degrees")
          .andThen(drivebase.driveToPose(new Pose2d(new Translation2d(1.2, 1.2), Rotation2d.fromDegrees(45)))
              .andThen(new WaitCommand(3)
                  .andThen(drivebase.driveToPose(new Pose2d(new Translation2d(1.2, 1.2), Rotation2d.fromDegrees(0))))
                  .andThen(myLogf("Turn to 0 degrees"))))); // Run for 3 seconds;

    if (shooterSubsystem != null) {
      m_driverController.povUp().whileTrue(shooterSubsystem.cmdDisableShooter());

      m_driverController.povRight().whileTrue(shooterSubsystem.cmdSetShooterSpeedLow());

      m_driverController.povDown().whileTrue(shooterSubsystem.cmdSetShooterSpeedMedium());

      m_driverController.povLeft().whileTrue(shooterSubsystem.cmdSetShooterSpeedHigh());
    }
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // An example command will be run in autonomous
    return Autos.exampleAuto(exampleSubsystem);
  }  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   * @throws org.json.simple.parser.ParseException
   * @throws FileVersionException
   */
  public Command getAutonomousCommand(String path, boolean pathPlanner) {
    logf("Run path:%s planner:%b", path, pathPlanner);
    if (pathPlanner) {
      // Use for path from PathPlanner
      return drivebase.getAutonomousCommand(path);
    } else {
      // Use for Choreo path
      try {
        logf("Path:%s", path);
        PathPlannerPath choreoPath = PathPlannerPath.fromChoreoTrajectory(path);
        logf("Path for choreo:%s", choreoPath);
        Command cmd = AutoBuilder.followPath(choreoPath);
        cmd.addRequirements(drivebase);
        return cmd;
      } catch (Exception e) {
        e.printStackTrace();
        return Commands.print("Failed to load path");
      }
    }
  }

  public Command myLogf(String pattern, Object... args) {
    return new InstantCommand(() -> logf(pattern, args));
  }

  double getDriveXInverted() {
    return - m_driverController.getRightX();
  }
}
