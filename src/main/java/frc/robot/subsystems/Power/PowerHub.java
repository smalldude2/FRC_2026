package frc.robot.subsystems.Power;

import edu.wpi.first.wpilibj.PowerDistribution;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.PowerDistribution.ModuleType;

public class PowerHub extends SubsystemBase {
    private final int POWER_CANBUS_ID = 19;
    private PowerDistribution pdh = new PowerDistribution(POWER_CANBUS_ID, ModuleType.kRev);

    @Override
    public void periodic() {
        double voltage = pdh.getVoltage();
        SmartDashboard.putNumber("Voltage", voltage);

        double temperature = pdh.getTemperature();
        SmartDashboard.putNumber("Temperature", temperature);

        // Read and display the total current of all channels
        double totalCurrent = pdh.getTotalCurrent();
        SmartDashboard.putNumber("Total Current", totalCurrent);

        // Read and display currents for individual channels (example: channels 0 to 23
        // for PDH)
        // Adjust the channel numbers based on your setup
        for (int channel = 0; channel < 24; channel++) {
            double channelCurrent = pdh.getCurrent(channel);
            SmartDashboard.putNumber("Current Channel " + channel, channelCurrent);
        }
    }
}