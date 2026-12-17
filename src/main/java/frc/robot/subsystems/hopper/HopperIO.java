package frc.robot.subsystems.hopper;

import org.littletonrobotics.junction.AutoLog;

public interface HopperIO {
  @AutoLog
  public static class HopperIOInputs {
    public boolean connected = false;
    public double velocityRotPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double temperatureCelsius = 0.0;

    // Only tracked in simulation.
    public int fuelCount = 0;
  }

  public default void updateInputs(HopperIOInputs inputs) {}

  /** Run the rollers at a duty cycle in [-1, 1]. */
  public default void setPercent(double percent) {}

  /** Seed the stored fuel count. Only meaningful in simulation. */
  public default void setFuelCount(int count) {}
}
