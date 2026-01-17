package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.utilities.LimelightHelpers;

public class VisionSubsystem extends SubsystemBase {

    String limelight;

    double tx;
    double ty;
    double ta;

    boolean hasTarget;
    boolean multipleTargets;

    LimelightHelpers.PoseEstimate poseEstimate;

    public VisionSubsystem(String limelight) {
        this.limelight = limelight;
    }

    @Override
    public void periodic() {

        tx = LimelightHelpers.getTX(limelight);
        ty = LimelightHelpers.getTY(limelight);
        ta = LimelightHelpers.getTA(limelight);

        hasTarget = LimelightHelpers.getTV(limelight);
        poseEstimate = LimelightHelpers.getBotPoseEstimate_wpiBlue(limelight);

    }

}
