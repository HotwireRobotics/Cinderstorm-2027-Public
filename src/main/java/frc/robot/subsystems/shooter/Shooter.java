package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Systerface;
import frc.robot.constants.Constants;
import frc.robot.subsystems.Logs;
import frc.robot.subsystems.shooter.ShooterIO.Wheel;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class Shooter extends SubsystemBase implements Systerface {
  private final ShooterIO io;
  private final ShooterIOInputsAutoLogged inputs = new ShooterIOInputsAutoLogged();
  private final Supplier<AngularVelocity> velocity;

  private final Debouncer debouncer = new Debouncer(Constants.Shooter.kDebounce.in(Seconds));

  public enum State {
    STOPPED,
    FIRING
  }

  private State state = State.STOPPED;

  public Shooter(ShooterIO io, Supplier<AngularVelocity> velocity) {
    this.io = io;
    this.velocity = velocity;
  }

  @Override
  public Object getState() {
    return state;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Shooter", inputs);
    Logs.log(this, state);
  }

  public void start() {
    AngularVelocity target = velocity.get();
    if (target.equals(RPM.of(0))) {
      stall();
    } else {
      io.setVelocity(target);
      state = State.FIRING;
    }
  }

  public void stall() {
    io.stop();
    state = State.STOPPED;
  }

  public boolean isReady() {
    return debouncer.calculate(isNear(Wheel.LEFT) && isNear(Wheel.RIGHT));
  }

  private boolean isNear(Wheel wheel) {
    return RotationsPerSecond.of(inputs.velocityRotPerSec[wheel.ordinal()])
        .isNear(velocity.get(), Constants.Shooter.kVelocityTolerance);
  }

  public Command run() {
    return runOnce(this::start);
  }

  public Command halt() {
    return runOnce(this::stall);
  }

  /** Quasistatic and dynamic SysId routines in both directions for one wheel. */
  private Command sysId(Wheel wheel) {
    SysIdRoutine routine =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                null,
                null,
                (sysIdState) ->
                    Logger.recordOutput("Shooter/SysId/" + wheel, sysIdState.toString())),
            new SysIdRoutine.Mechanism(
                (voltage) -> io.setVoltage(wheel, voltage.in(Volts)), null, this));

    return Commands.sequence(
        routine.quasistatic(SysIdRoutine.Direction.kForward),
        routine.quasistatic(SysIdRoutine.Direction.kReverse),
        routine.dynamic(SysIdRoutine.Direction.kForward),
        routine.dynamic(SysIdRoutine.Direction.kReverse));
  }

  public Command sysIdRightAnalysis() {
    return sysId(Wheel.RIGHT);
  }

  public Command sysIdLeftAnalysis() {
    return sysId(Wheel.LEFT);
  }

  public Command sysIdFeederAnalysis() {
    return sysId(Wheel.FEEDER);
  }
}
