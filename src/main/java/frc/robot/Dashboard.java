package frc.robot;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class Dashboard {

  /** A boolean dashboard toggle. */
  public static class Toggle {
    private final String key;
    private final boolean def;

    public Toggle(String key, boolean defaultValue) {
      this.key = key;
      this.def = defaultValue;

      SmartDashboard.putBoolean(key, defaultValue);
    }

    /** Get the current value of the toggle from the SmartDashboard. */
    public boolean get() {
      return SmartDashboard.getBoolean(key, def);
    }
  }

  public static final Toggle visionEnabled = new Toggle("Dashboard/Limelight Vision", true);
  public static final Toggle alignmentRequirement =
      new Toggle("Dashboard/Alignment Requirement", true);
}
