package frc.robot.subsystems.hopper;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Systerface;
import frc.robot.subsystems.Logs;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class Hopper extends SubsystemBase implements Systerface {
  private final HopperIO io;
  private final HopperIOInputsAutoLogged inputs = new HopperIOInputsAutoLogged();
  private final Supplier<Double> speed;

  public enum State {
    STOPPED,
    FEEDING
  }

  private State state = State.STOPPED;

  public Hopper(HopperIO io, Supplier<Double> speed) {
    this.io = io;
    this.speed = speed;
  }

  @Override
  public Object getState() {
    return state;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Hopper", inputs);
    Logs.log(this, state);
  }

  private void apply(double percent) {
    io.setPercent(percent);
    state = (percent == 0) ? State.STOPPED : State.FEEDING;
  }

  /** Run the hopper at the supplied speed. */
  public Command run() {
    return runOnce(() -> apply(speed.get()));
  }

  /** Immediately stop the hopper, outside of the command scheduler. */
  public void stop() {
    apply(0);
  }

  /** Halt the hopper. */
  public Command halt() {
    return runOnce(() -> apply(0));
  }

  /** Stored fuel. Only tracked in simulation. */
  public int getFuelCount() {
    return inputs.fuelCount;
  }

  /** Seed the stored fuel count. Only meaningful in simulation. */
  public void preload(int count) {
    io.setFuelCount(count);
  }
}
