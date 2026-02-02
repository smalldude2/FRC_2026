package frc.robot.subsystems.Vision;

import static frc.robot.utilities.Util.logf;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;
import frc.robot.subsystems.Drive.SwerveSubsystem;
import frc.robot.utilities.LimelightHelpers;
import java.util.Optional;

/** FRC robot code to interface with Limelight and display pose data. */
public class VisionV2Subsystem extends SubsystemBase {
  // Limelight NetworkTable
  private NetworkTable limelightTable;
  ;
  private SwerveSubsystem swerveDrive; // Your SwerveDrive class
  // Robot pose
  private Pose2d robotPose;
  private LimelightHelpers ll;
  AprilTagFieldLayout fieldLayout;
  double testYaw = 0;

  StructPublisher<Pose2d> publisher =
      NetworkTableInstance.getDefault().getStructTopic("MyVision", Pose2d.struct).publish();

  public VisionV2Subsystem(SwerveSubsystem swerveDrive) {
    this.swerveDrive = swerveDrive;
    // Initialize connection to Limelight's NetworkTable
    limelightTable = NetworkTableInstance.getDefault().getTable("limelight");
    // Initialize pose object
    robotPose = new Pose2d();

    try {
      // Load the default field layout (2025 FRC field)
      fieldLayout =
          AprilTagFieldLayout.loadField(
              AprilTagFields.k2026RebuiltWelded); // Or kDefaultField for the
      // current season
    } catch (Exception e) {
      // Handle error: e.g., log or use a fallback layout
      fieldLayout = null;
    }
    LimelightHelpers.SetIMUMode("limelight", 4);
  }

  @Override
  public void periodic() {
    // Retrieve pose data from Limelight (botpose_wpiblue or botpose_wpired)
    double[] poseArray =
        limelightTable.getEntry("botpose_orb_wpiblue").getDoubleArray(new double[6]);

    // Check if valid pose data is received
    if (poseArray.length >= 6) {
      double x = poseArray[0]; // X position in meters
      double y = poseArray[1]; // Y position in meters
      double yaw = poseArray[5]; // Yaw in degrees
      double valid = limelightTable.getEntry("tv").getDouble(0);

      LimelightHelpers.SetRobotOrientation("limelight", testYaw, 0, 0, 0, 0, 0);

      if (Robot.count % 100 == 0 && valid == 1.0) {
        int tag = (int) limelightTable.getEntry("tid").getDouble(0);
        Optional<Pose3d> tagPoseOpt = fieldLayout.getTagPose(tag);
        Pose3d tagPose = tagPoseOpt.get();
        Pose2d p2 = tagPose.toPose2d();
        testYaw += 10;
        if (testYaw > 260) testYaw = 0;
        logf(
            "LimeLight tag:%d Pose x:%.3f y:%.3f angle:%.3f delta x:%.3f y:%.3f angle:%.2f testYaw:%.2f",
            tag, x, y, yaw, x - p2.getX(), y - p2.getY(), p2.getRotation().getDegrees(), testYaw);
      }

      if (valid < 1.0) {
        // No valid target
        SmartDashboard.putString("Robot Pose", "No valid target");
        return;
      }

      // Create Pose2d object
      robotPose = new Pose2d(x, y, Rotation2d.fromDegrees(yaw));

      // Display pose data on SmartDashboard
      SmartDashboard.putNumber("Pose X (meters)", robotPose.getX());
      SmartDashboard.putNumber("Pose Y (meters)", robotPose.getY());
      SmartDashboard.putNumber("Pose Rotation (degrees)", robotPose.getRotation().getDegrees());
      SmartDashboard.putString("Robot Pose", robotPose.toString());

      // Get the timestamp of the measurement from the Limelight (latency)
      // 'tstamp' is the pipeline latency plus capture latency
      double latencySeconds = limelightTable.getEntry("tstamp").getDouble(0.0) / 1000.0;
      double currentTime = Timer.getFPGATimestamp();
      double imageCaptureTime = currentTime - latencySeconds;

      // Add the vision measurement to the SwerveDrive pose estimator
      // You can optionally tune standard deviations here; see YAGSL docs for "Tuning
      // out Drift"
      swerveDrive.getSwerveDrive().addVisionMeasurement(robotPose, imageCaptureTime);
      SmartDashboard.putNumberArray("LimelightBotPose", poseArray);

      publisher.set(robotPose);

    } else {
      // Display error if no valid pose data
      SmartDashboard.putString("Robot Pose", "No valid pose data");
    }
  }
}
