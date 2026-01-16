package frc.robot.commands;

import static frc.robot.utilities.Util.logf;

import java.util.Optional;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.LimelightHelpers;
import frc.robot.LimelightHelpers.PoseEstimate;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;

public class DriveToTag extends Command {
  /** Creates a new ReplaceMeCommand. */
  int driveToTag;
  int tag;
  AprilTagFieldLayout fieldLayout;
  private double tx, ty, tid;
  //private double distToTarget;
  //private boolean hasTarget;
  Pose2d newPose;
  boolean finished = false;
  SwerveSubsystem swerve;
  boolean moving = false;
  boolean useLimelight = false;
  int myCount = 0;

  StructPublisher<Pose2d> publisher = NetworkTableInstance.getDefault()
      .getStructTopic("MyPose", Pose2d.struct).publish();

  StructArrayPublisher<Pose2d> arrayPublisher = NetworkTableInstance.getDefault()
      .getStructArrayTopic("MyPoseArray", Pose2d.struct).publish();

  // tag -- > 0 drive to that tag, 0 - drive to visible tag,
  public DriveToTag(SwerveSubsystem swerve, int driveToTag) {
    this.driveToTag = driveToTag;
    this.swerve = swerve;
    addRequirements(swerve);

    try {
      // Load the default field layout (2025 FRC field)
      fieldLayout = AprilTagFieldLayout.loadField(AprilTagFields.k2025ReefscapeAndyMark); // Or kDefaultField for the
                                                                                          // current season
    } catch (Exception e) {
      // Handle error: e.g., log or use a fallback layout
      fieldLayout = null;
    }
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    if (driveToTag == 0) {
      // Get visisble tag from limelight when tag == 0
      // Force tag to 18 for testing
      tag = 17;
      logf("************* Drive to tag:%d ******************", tag);
      myCount = 50;
      moving = false;
      finished = false;
    }

    Optional<Pose3d> tagPoseOpt = fieldLayout.getTagPose(tag);
    if (tagPoseOpt.isPresent()) {
      Pose3d tagPose = tagPoseOpt.get();
      Pose2d p2 = tagPose.toPose2d();
      Transform2d backTransform = new Transform2d(
          new Translation2d(.25, -.2), // -0.5m in robot's X, 0 in Y
          new edu.wpi.first.math.geometry.Rotation2d(Math.PI-.3) // 180 degreeo rotation
      );
      newPose = p2.transformBy(backTransform);
      logf("Drive to Tag %d pose:%s ", tag, newPose.toString());
      SmartDashboard.putString("April Tag: ", newPose.toString());
      publisher.set(p2);
    } else {
      System.out.println("Tag ID " + tag + " not found in field layout.");
    }
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    // if(moving) {
    //   logf("Driving myCount:%d", myCount);
    //   myCount--;
    //   if (myCount < 0) {
    //     finished = true;
    //     //finished =  false;
    //   }
    //   return;
    // }
    if (useLimelight) {
      // This must be redone i.e. update robot pose with limelight
      PoseEstimate pe = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2("limelight");
      //distToTarget = pe.avgTagDist;
      Pose2d robotPose = LimelightHelpers.getBotPose2d("limelight");
      Pose2d fieldPose = LimelightHelpers.getBotPose2d_wpiBlue("limelight");
      tx = LimelightHelpers.getTX("limelight");
      ty = LimelightHelpers.getTY("limelight");
      tid = LimelightHelpers.getFiducialID("limelight");
      //hasTarget = LimelightHelpers.getTV("limelight");
      Rotation2d r = new Rotation2d(Math.PI / 8);
      Pose2d p2 = new Pose2d(tx, ty, r);
      if (tid <= 0) {
        logf("****** No Tag to drive to  *******");
        finished = true;
        return;
      }
    } else {
      logf("Drive to pose:%s", newPose.toString());
      // swerve.driveToPose(new Pose2d(new Translation2d(4, 4),
      // Rotation2d.fromDegrees(45)));
       swerve.driveToPose(newPose).schedule();
       //swerve.driveToPose(newPose);
       moving = true;
       finished = false;
    }
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    logf("Complete drive to tag interupted:%b", interrupted);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    logf("isFinished:%b", finished);
    return finished;
  }

}
