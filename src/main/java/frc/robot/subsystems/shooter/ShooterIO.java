package frc.robot.subsystems.shooter;

import edu.wpi.first.units.measure.AngularVelocity;
import org.littletonrobotics.junction.AutoLog;

public interface ShooterIO {
  /** Wheels in the order they appear in the input arrays. */
  public enum Wheel {
    LEFT,
    RIGHT,
    FEEDER
  }

  @AutoLog
  public static class ShooterIOInputs {
    public boolean[] connected = new boolean[3];
    public double[] velocityRotPerSec = new double[3];
    public double[] appliedVolts = new double[3];
    public double[] supplyCurrentAmps = new double[3];
    public double[] temperatureCelsius = new double[3];
  }

  public default void updateInputs(ShooterIOInputs inputs) {}

  /** Run every wheel at a closed-loop velocity. */
  public default void setVelocity(AngularVelocity velocity) {}

  /** Coast every wheel to a stop. */
  public default void stop() {}

  /** Open-loop voltage on a single wheel, for characterization. */
  public default void setVoltage(Wheel wheel, double volts) {}
}
