package frc.robot.utilities;

import java.text.DateFormat;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.TimeZone;

public class Util {
    
    public static void logf(String pattern, Object... arguments) {
    try {
      DateFormat dateFormat = new SimpleDateFormat("HH:mm:ss-SSS ");
      dateFormat.setTimeZone(TimeZone.getTimeZone("America/New_York"));
      System.out.printf((dateFormat.format(new Date()) + pattern + "\n"), arguments);
    } catch (Exception e) {
      System.err.println("\nAn error occurred while logging! Pattern: " + pattern);
      e.printStackTrace();
    }
  }
}
