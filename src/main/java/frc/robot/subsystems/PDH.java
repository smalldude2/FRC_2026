package frc.robot.subsystems;

import edu.wpi.first.wpilibj.PowerDistribution;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.PowerDistribution.ModuleType;
import static frc.robot.utilities.Util.logf;

/**
 * A sample Java program for reading currents from a Power Distribution Hub
 * (PDH) in a FIRST Robotics Competition (FRC) context.
 * This assumes the use of WPILib and a REV Power Distribution Hub connected via
 * CAN (default CAN ID 1).
 * The program reads the total current, individual channel currents, voltage,
 * and temperature, and displays them on the SmartDashboard.
 */
public class PDH extends SubsystemBase {
    // Initialize the Power Distribution Hub with CAN ID 1 and REV module type
    private PowerDistribution pdh = new PowerDistribution(19, ModuleType.kRev);

    @Override
    public void periodic() {
        // This method will be called once per scheduler run
        // Read and display the bus voltage
        double voltage = pdh.getVoltage();
        SmartDashboard.putNumber("Voltage", voltage);
        //logf("Voltage:%.2f", voltage);

        // Read and display the temperature in Celsius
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