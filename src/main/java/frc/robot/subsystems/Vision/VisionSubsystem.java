package frc.robot.subsystems.Vision;

import java.util.NoSuchElementException;
import java.util.Optional;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.utilities.LimelightHelpers;
import frc.robot.utilities.Util;


public class VisionSubsystem extends SubsystemBase {

    // default name of empty string gets the first-enumerated camera from NT
    private final String VISION_LIMELIGHT_NAME = "";
    private final Field2d m_field = new Field2d();

    // TODO: figure out how to allow limelight variables to be used outside subsystem without making public 
    // limelight1 represents a string identifier used to lookup the limelight data via Limelight helper functions.
    private String m_limelightRef = VISION_LIMELIGHT_NAME;

    public VisionSubsystem() {
        setupSmartDashboard();
    }

    public VisionSubsystem(String limelight1) {
        this.m_limelightRef = limelight1;
        setupSmartDashboard();
    }

    private void setupSmartDashboard() {
        SmartDashboard.putData("Field", m_field);
    }

    @Override
    public void periodic() {
        // update the field representation on the dashboard
        updateSmartDashboard(m_field);
    }

    @Override
    public void simulationPeriodic() {
        updateSmartDashboard(m_field);
    }


    /**
     * Get the current robot pose on the field. This considers which alliance
     * the robot is assigned to according to DriverStation.getAlliance.
     * 
     * @throws UnknownAllianceError when Alliance is unknown
     * @return Optional<Pose2d> of the robot's position relative to the field
     */
    public Optional<Pose2d> getMaybeRobotPose() throws UnknownAllianceError {
        Optional<DriverStation.Alliance> maybeAlliance = DriverStation.getAlliance();
        try {
            switch (maybeAlliance.get()) {
                case Blue:
                    return Optional.of(LimelightHelpers.getBotPose2d_wpiBlue(VISION_LIMELIGHT_NAME));
                case Red:
                    return Optional.of(LimelightHelpers.getBotPose2d_wpiRed(VISION_LIMELIGHT_NAME));
                default:
                    return Optional.empty();
            }
        } catch (NoSuchElementException e) {
            throw new UnknownAllianceError();
        }
    }

    public void updateSmartDashboard(Field2d m_field) {
        try {
            m_field.setRobotPose(getMaybeRobotPose().get());
        } catch (Exception e) {
            if (getCycleCount() % 20 == 0) {
                Util.logf("updating smartdashboard: %s\n", e.getMessage());
            }
        }
    }

    public class UnknownAllianceError extends Exception {
        UnknownAllianceError() { 
            super("alliance is unknown to DriverStation");
        }
    }

    // Used to reduce noisy logs
    private int _cycleCount = 0;
    private int getCycleCount() {
        if (_cycleCount > 32767) {
            _cycleCount = 0;
        }

        return _cycleCount++;
    }
}
