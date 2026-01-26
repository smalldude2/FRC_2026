package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.utilities.LimelightHelpers;

public class VisionSubsystem extends SubsystemBase {

    private boolean hasTarget;
    private boolean multipleTargets;

    private LimelightHelpers.PoseEstimate poseEstimate1;
    private LimelightHelpers.PoseEstimate poseEstimate2;

    private double tx;
    private double ty;
    private double ta;

    // TODO: figure out how to allow limelight variables to be used outside subsystem without making public 
    private String limelight1;
    private String limelight2;

    public VisionSubsystem(String limelight1, String limelight2) {
        this.limelight1 = limelight1;
        this.limelight2 = limelight2;

    }

    @Override
    public void periodic() {   

    }

    /**
     * Gets targeted X offset from the center of the camera specified
     * 
     * @param limelight limelight camera string
     */ 
    public double getTX(String limelight) {
        return LimelightHelpers.getTX(limelight);
    }


    /**
     * Gets targeted Y offset from the center of the camera specified
     * 
     * @param limelight limelight camera string
     */ 
    public double getTY(String limelight) {
        return LimelightHelpers.getTY(limelight);
    }


    /**
     * Gets the targets area as a percentage of the image (0-100%)
     * 
     * @param limelight limelight camera specified
     */
    public double getTA(String limelight) {
        return LimelightHelpers.getTA(limelight);
    }

}
