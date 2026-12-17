package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.Subsystem;
import org.littletonrobotics.junction.Logger;

public class Logs {
  /** Log subsystem state. Call periodically from the subsystem's periodic method. */
  public static void log(Subsystem subsystem, Object state) {
    Logger.recordOutput("States/" + subsystem.getName() + '/', state.toString());
  }

  /** Log an arbitrary key-value pair. */
  public static void write(String key, Object value) {
    Logger.recordOutput(key, value.toString());
  }
}
