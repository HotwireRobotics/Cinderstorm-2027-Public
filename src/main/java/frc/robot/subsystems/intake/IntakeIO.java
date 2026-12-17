package frc.robot.subsystems.intake;

import edu.wpi.first.units.measure.Angle;
import org.littletonrobotics.junction.AutoLog;

public interface IntakeIO {
  @AutoLog
  public static class IntakeIOInputs {
    public boolean rollersConnected = false;
    public double rollersVelocityRotPerSec = 0.0;
    public double rollersAppliedVolts = 0.0;
    public double rollersSupplyCurrentAmps = 0.0;

    public boolean wristConnected = false;
    public double wristPositionRot = 0.0;
    public double wristTargetRot = 0.0;
    public double wristAppliedVolts = 0.0;
    public double wristSupplyCurrentAmps = 0.0;
  }

  public default void updateInputs(IntakeIOInputs inputs) {}

  /** Run the rollers at a duty cycle in [-1, 1]. */
  public default void setRollerPercent(double percent) {}

  /** Drive the wrist to a position. */
  public default void setWristPosition(Angle position) {}
}
