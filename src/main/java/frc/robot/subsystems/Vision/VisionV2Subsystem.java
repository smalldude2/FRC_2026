package frc.robot.subsystems.Vision;

import static frc.robot.utilities.Util.logf;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;
import frc.robot.subsystems.Drive.SwerveSubsystem;

/**
 * FRC robot code to interface with Limelight and display pose data.
 */
public class VisionV2Subsystem extends SubsystemBase {
    // Limelight NetworkTable
    private NetworkTable limelightTable;
;
    private SwerveSubsystem swerveDrive = new SwerveSubsystem(); // Your SwerveDrive class
    // Robot pose
    private Pose2d robotPose;

    public VisionV2Subsystem(SwerveSubsystem swerveDrive) {
        // Initialize connection to Limelight's NetworkTable
        this.swerveDrive = swerveDrive;
        // Initialize pose
        limelightTable = NetworkTableInstance.getDefault().getTable("limelight");
        robotPose = new Pose2d();
    }

    @Override
    public void periodic() {
        // Retrieve pose data from Limelight (botpose_wpiblue or botpose_wpired)
        double[] poseArray = limelightTable.getEntry("botpose_wpiblue").getDoubleArray(new double[6]);

        if (Robot.count % 500 == 0) {
            logf("LimeLight Pose:%s", poseArray[0]);
        }
        // Check if valid pose data is received
        if (poseArray.length >= 6) {
            // Extract X, Y, and rotation (yaw) from pose array
            double valid = limelightTable.getEntry("tv").getDouble(0);
            if (valid < 1.0 ) {
                // No valid target
                SmartDashboard.putString("Robot Pose", "No valid target");
                return;
            }
            double x = poseArray[0]; // X position in meters
            double y = poseArray[1]; // Y position in meters
            double yaw = poseArray[5]; // Yaw in degrees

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
        } else {
            // Display error if no valid pose data
            SmartDashboard.putString("Robot Pose", "No valid pose data");
        }
    }
}