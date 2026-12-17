package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Frequency;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Systerface;
import frc.robot.subsystems.Logs;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class Intake extends SubsystemBase implements Systerface {
  private final IntakeIO io;
  private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();
  private final Supplier<Double> speed;

  private Angle target = Degrees.of(0);

  public enum State {
    STOPPED,
    INTAKING
  }

  private State state = State.STOPPED;

  public Intake(IntakeIO io, Supplier<Double> speed) {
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
    Logger.processInputs("Intake", inputs);
    Logs.log(this, state);
  }

  private void applyRollers(double percent) {
    io.setRollerPercent(percent);
    state = (percent == 0) ? State.STOPPED : State.INTAKING;
  }

  /** Run the rollers at the supplied speed. */
  public Command run() {
    return runOnce(() -> applyRollers(speed.get()));
  }

  /** Immediately stop the rollers, outside of the command scheduler. */
  public void stopRollers() {
    applyRollers(0);
  }

  /** Halt the rollers. */
  public Command halt() {
    return runOnce(() -> applyRollers(0));
  }

  /** Repeatedly raise and lower the wrist to agitate fuel. */
  public Command oscillateArm(Angle angle, Frequency frequency) {
    Time period = Seconds.of(1 / (2 * frequency.in(Hertz)));
    Command group =
        Commands.sequence(
                lowerWrist(), Commands.waitTime(period), raiseWrist(angle), Commands.waitTime(period))
            .repeatedly();
    group.addRequirements(this);
    return group;
  }

  public Command raiseWrist(Angle angle) {
    return Commands.runOnce(() -> setWrist(angle));
  }

  public Command lowerWrist() {
    return Commands.runOnce(() -> setWrist(Degrees.of(0)));
  }

  public Command emergency() {
    return Commands.runOnce(() -> setWrist(Degrees.of(90)));
  }

  private void setWrist(Angle angle) {
    target = angle;
    io.setWristPosition(angle);
  }

  public Angle getTarget() {
    return target;
  }

  /** Measured wrist position. */
  public Angle getWristAngle() {
    return Rotations.of(inputs.wristPositionRot);
  }
}
