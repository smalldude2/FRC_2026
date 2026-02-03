// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static frc.robot.utilities.Util.logf;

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
import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.DriveToNearestTag;
import frc.robot.commands.DriveToNearestTagV2;
import frc.robot.commands.DriveToTag;
import frc.robot.commands.DriveXMetersAtYDegrees;
import frc.robot.commands.MyDriveToPose;
import frc.robot.commands.ShowAllTags;
import frc.robot.subsystems.Drive.DriveConstants;
import frc.robot.subsystems.Drive.SwerveSubsystem;
import frc.robot.subsystems.Intake.IntakeSubsystem;
import frc.robot.subsystems.Power.PowerHub;
import frc.robot.subsystems.Shooter.ShooterSubsystem;
import frc.robot.subsystems.Vision.VisionSubsystem;
import swervelib.SwerveInputStream;

public class RobotContainer {
  private ShooterSubsystem m_shooterSubsystem;
  private final SwerveSubsystem m_drivebase = new SwerveSubsystem();
  private final IntakeSubsystem intake = new IntakeSubsystem();
  private final PowerHub m_powerHub = new PowerHub();
  public final VisionSubsystem VisionSubsystem = new VisionSubsystem(m_drivebase);

  private final SendableChooser<Command> m_autonomousChooser = new SendableChooser<>();

  private final CommandXboxController m_driverController =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);

  SwerveInputStream driveAngularVelocity =
      SwerveInputStream.of(
              m_drivebase.getSwerveDrive(),
              () -> m_driverController.getLeftY() * -1,
              () -> m_driverController.getLeftX() * -1)
          .withControllerRotationAxis(m_driverController::getRightX)
          .deadband(DriveConstants.DEADBAND)
          .scaleTranslation(0.8)
          .allianceRelativeControl(true);

  SwerveInputStream driveDirectAngle =
      driveAngularVelocity
          .copy()
          .withControllerHeadingAxis(m_driverController::getRightX, m_driverController::getRightY)
          .headingWhile(true);

  Command driveFieldOrienteCommand = m_drivebase.driveFieldOriented(driveAngularVelocity);

  // Command driveFieldOrientedDirectAngle =
  // drivebase.driveFieldOriented(driveDirectAngle);
  // Command driveFieldOrientedAngularVelocity =
  // drivebase.driveFieldOriented(driveAngularVelocity);

  public RobotContainer() {
    m_shooterSubsystem = new ShooterSubsystem();
    configureAutoChooser();
    configureBindings();
    m_drivebase.setDefaultCommand(driveFieldOrienteCommand);
  }

  private void configureAutoChooser() {
    m_autonomousChooser.setDefaultOption(
        "Test Auto Path Planner", getAutonomousCommand("TestAuto", true));
    m_autonomousChooser.addOption(
        "Move up and back Choreo", getAutonomousCommand("MoveUpAndBack", false));
    // m_autonomousChooser.addOption("Path With Command",
    // getAutonomousCommand("PathwithCommand", false));
    m_autonomousChooser.addOption("Move To Hub", getAutonomousCommand("MoveToHub", false));
    m_autonomousChooser.addOption("Show All Tags", new ShowAllTags(m_drivebase));
    m_autonomousChooser.addOption("Drive to tag 22", new DriveToTag(m_drivebase, 22));
    m_autonomousChooser.addOption("Drive to nearest tag", new DriveToNearestTag(m_drivebase));
    m_autonomousChooser.addOption("Drive to nearest tag V2", new DriveToNearestTagV2(m_drivebase));
    m_autonomousChooser.addOption(
        "Drive 1 meter at 45 deg", new DriveXMetersAtYDegrees(m_drivebase, 1, .25, 45));
    m_autonomousChooser.addOption(
        "Drive 1 meter at 0 deg", new DriveXMetersAtYDegrees(m_drivebase, 1, .25, 0));
    m_autonomousChooser.addOption(
        "Drive 1 meter at 90 deg", new DriveXMetersAtYDegrees(m_drivebase, 1, .25, 90));
    m_autonomousChooser.addOption(
        "My PID base Drive 3,3,45",
        new MyDriveToPose(
            m_drivebase, new Pose2d(new Translation2d(3, 3), Rotation2d.fromDegrees(45))));
    m_autonomousChooser.addOption("Log Test", new InstantCommand(() -> logf("Test\n")));
    // Put the chooser on the dashboard so it appears as a dropdown
    SmartDashboard.putData("Auto Chooser", m_autonomousChooser);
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
    m_driverController
        .start()
        .onTrue(
            Commands.runOnce(
                    () ->
                        m_drivebase.resetOdometry(
                            new Pose2d(1.2, 1.2, new Rotation2d(Units.degreesToRadians(0)))))
                .andThen(myLogf("Reset Pose to 1.2,1.2,0")));

    m_driverController
        .back()
        .onTrue(
            (m_drivebase.driveToPose(
                new Pose2d(new Translation2d(1.2, 1.2), Rotation2d.fromDegrees(45)))));

    m_driverController
        .a()
        .onTrue((Commands.runOnce(m_drivebase::zeroGyro)).andThen(myLogf("Reset Gyro")));

    m_driverController.b().whileTrue(Commands.runOnce(m_drivebase::lock, m_drivebase).repeatedly());

    // m_driverController.y().onTrue(getAutonomousCommand("AllReef", false));
    // povUp move to Tag 18 the back to 1.2,1.2
    boolean shoot = true;
    if (!shoot) {
      m_driverController
          .povUp()
          .onTrue(
              m_drivebase
                  .driveToPose(
                      new Pose2d(new Translation2d(2.97, 4.025), Rotation2d.fromDegrees(0)))
                  .andThen(new WaitCommand(2))
                  .andThen(
                      m_drivebase
                          .driveToPose(
                              new Pose2d(new Translation2d(1.2, 1.2), Rotation2d.fromDegrees(45)))
                          .andThen(
                              new InstantCommand(() -> logf("Translation to 1.2,1.2 complete")))));
      m_driverController
          .povRight()
          .onTrue(
              new InstantCommand(() -> logf("%s", m_autonomousChooser.getSelected().getName())));
      m_driverController
          .povRight()
          .onTrue(new InstantCommand(() -> m_autonomousChooser.getSelected().schedule()));
      // driverXbox.povDown().whileTrue(new DriveToAprilTag(drivebase, camera, 17));
      // driverXbox.povDown().whileTrue(
      // new DriveToTag(drivebase, 0));
      // new DriveToTag(drivebase, 0).andThen(new InstantCommand(() -> logf("Drive to
      // nearest tag complete"))));
      m_driverController
          .povDown()
          .onTrue(
              new MyDriveToPose(
                  m_drivebase,
                  new Pose2d(new Translation2d(2.3, 3.8), Rotation2d.fromDegrees(180))));
      m_driverController.povLeft().whileTrue(m_drivebase.driveToDistanceCommand(4, 5));
      m_driverController.leftTrigger().whileTrue(intake.cmdIntake()).onFalse(intake.cmdStopSpin());
      m_driverController.rightTrigger().whileTrue(intake.cmdEject()).onFalse(intake.cmdStopSpin());
      m_driverController
          .leftBumper()
          .whileTrue(
              myLogf("Turn to 45 degrees")
                  .andThen(
                      m_drivebase
                          .driveToPose(
                              new Pose2d(new Translation2d(1.2, 1.2), Rotation2d.fromDegrees(45)))
                          .andThen(
                              new WaitCommand(3)
                                  .andThen(
                                      m_drivebase.driveToPose(
                                          new Pose2d(
                                              new Translation2d(1.2, 1.2),
                                              Rotation2d.fromDegrees(0))))
                                  .andThen(myLogf("Turn to 0 degrees"))))); // Run for

    } else {
      m_driverController.povUp().whileTrue(m_shooterSubsystem.cmdDisableShooter());
      m_driverController.povRight().whileTrue(m_shooterSubsystem.cmdSetShooterSpeedLow());
      m_driverController.povDown().whileTrue(m_shooterSubsystem.cmdSetShooterSpeedMedium());
      m_driverController.povLeft().whileTrue(m_shooterSubsystem.cmdSetShooterSpeedHigh());
    }
  }

  /**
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
      return m_drivebase.getAutonomousCommand(path);
    } else {
      // Use for Choreo path
      try {
        logf("Path:%s", path);
        PathPlannerPath choreoPath = PathPlannerPath.fromChoreoTrajectory(path);
        logf("Path for choreo:%s", choreoPath);
        Command cmd = AutoBuilder.followPath(choreoPath);
        cmd.addRequirements(m_drivebase);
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
    return -m_driverController.getRightX();
  }

  //   private Command updateVisionCommand() {
  //     return visionV3
  //         .run(
  //             () -> {
  //               final Pose2d currentRobotPose = m_drivebase.getPose();
  //               final Optional<VisionV3Subsystem.Measurement> measurement =
  //                   visionV3.getMeasurement(currentRobotPose);
  //               measurement.ifPresent(
  //                   m -> {
  //                     m_drivebase
  //                         .getSwerveDrive()
  //                         .addVisionMeasurement(
  //                             m.poseEstimate.pose,
  //                             m.poseEstimate.timestampSeconds,
  //                             m.standardDeviations);
  //                   });
  //             })
  //         .ignoringDisable(true);
  //   }

  // Commented out the above because it may need to be restructured to fit the final
  // VisionSubsystem, but it doesn't need to be used for now
}
