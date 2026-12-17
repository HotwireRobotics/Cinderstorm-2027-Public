package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.InchesPerSecond;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.simulation.FuelField;
import frc.robot.simulation.Gamepiece;
import frc.robot.subsystems.hopper.HopperIOSim;

/** Simulated shooter. Launches fuel from the simulated hopper once the wheels are up to speed. */
public class ShooterIOSim implements ShooterIO {
  private static final DCMotor GEARBOX = DCMotor.getKrakenX60(1);

  // Matches the real Slot0 gains, in volts per rotation per second.
  private static final double KS = 0.25;
  private static final double KV = 0.12;
  private static final double KP = 0.8;

  // Fuel launched per second while feeding at speed.
  public static final double FIRE_RATE = 5.0;

  // Flywheel speed limit.
  private static final double MAX_ROT_PER_SEC = RPM.of(6500).in(RotationsPerSecond);

  // Flywheels must be at least this fast before fuel leaves the robot.
  private static final double MIN_LAUNCH_ROT_PER_SEC = 10.0;

  // Contact radius used to convert wheel speed to exit speed.
  private static final double WHEEL_RADIUS_METERS = Inches.of(1.2).in(Meters);

  // Launch geometry, robot-relative. Fuel leaves behind center and flies toward the front.
  private static final Angle HOOD_ANGLE = Degrees.of(70);
  private static final Angle LAUNCH_YAW = Degrees.of(0);
  private static final Distance LAUNCH_HEIGHT = Inches.of(14.759196);
  private static final Distance LAUNCH_FORWARD = Meters.of(-0.183302);

  // Shot-to-shot spread.
  private static final double SPEED_SPREAD_IN_PER_SEC = 16;
  private static final double YAW_SPREAD_DEG = 5;
  private static final double LATERAL_SPREAD_METERS = 0.235;

  private final HopperIOSim hopper;
  private final DCMotorSim[] wheels = new DCMotorSim[3];
  private final double[] appliedVolts = new double[3];

  private boolean closedLoop = false;
  private double targetRotPerSec = 0.0;
  private double shotProgress = 0.0;

  public ShooterIOSim(HopperIOSim hopper) {
    this.hopper = hopper;
    for (int i = 0; i < wheels.length; i++) {
      wheels[i] = new DCMotorSim(LinearSystemId.createDCMotorSystem(GEARBOX, 0.002, 1.0), GEARBOX);
    }
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    for (int i = 0; i < wheels.length; i++) {
      double measured = Units.radiansToRotations(wheels[i].getAngularVelocityRadPerSec());
      if (closedLoop) {
        appliedVolts[i] =
            KS * Math.signum(targetRotPerSec)
                + KV * targetRotPerSec
                + KP * (targetRotPerSec - measured);
      }
      appliedVolts[i] = MathUtil.clamp(appliedVolts[i], -12.0, 12.0);

      wheels[i].setInputVoltage(appliedVolts[i]);
      wheels[i].update(0.02);

      inputs.connected[i] = true;
      inputs.velocityRotPerSec[i] = Units.radiansToRotations(wheels[i].getAngularVelocityRadPerSec());
      inputs.appliedVolts[i] = appliedVolts[i];
      inputs.supplyCurrentAmps[i] = Math.abs(wheels[i].getCurrentDrawAmps());
    }

    launch(inputs);
  }

  /** Launch fuel from the hopper while it feeds a spun-up shooter. */
  private void launch(ShooterIOInputs inputs) {
    double flywheel =
        (inputs.velocityRotPerSec[Wheel.LEFT.ordinal()]
                + inputs.velocityRotPerSec[Wheel.RIGHT.ordinal()])
            / 2.0;
    double feeder = inputs.velocityRotPerSec[Wheel.FEEDER.ordinal()];

    if (!hopper.isFeeding() || flywheel < MIN_LAUNCH_ROT_PER_SEC || feeder < MIN_LAUNCH_ROT_PER_SEC) {
      shotProgress = 0.0;
      return;
    }

    shotProgress += FIRE_RATE * 0.02;
    while (shotProgress >= 1.0 && hopper.take()) {
      shotProgress -= 1.0;
      launch(FuelField.get().getPrimaryRobot(), flywheel);
    }
    shotProgress = Math.min(shotProgress, 1.0);
  }

  /** Launch one fuel from a robot with this shooter's geometry and spread. */
  public static void launch(Gamepiece.SimRobot robot, double flywheelRotPerSec) {
    flywheelRotPerSec = Math.min(flywheelRotPerSec, MAX_ROT_PER_SEC);
    LinearVelocity speed =
        MetersPerSecond.of(Units.rotationsToRadians(flywheelRotPerSec) * WHEEL_RADIUS_METERS);
    robot.launchFuel(
            speed.plus(InchesPerSecond.of(spread() * SPEED_SPREAD_IN_PER_SEC)),
            HOOD_ANGLE,
            LAUNCH_YAW.plus(Degrees.of(spread() * YAW_SPREAD_DEG)),
            LAUNCH_HEIGHT,
            LAUNCH_FORWARD,
            Meters.of(spread() * LATERAL_SPREAD_METERS));
  }

  /** Uniform random value in [-1, 1]. */
  private static double spread() {
    return 2 * Math.random() - 1;
  }

  @Override
  public void setVelocity(AngularVelocity velocity) {
    closedLoop = true;
    targetRotPerSec = MathUtil.clamp(velocity.in(RotationsPerSecond), -MAX_ROT_PER_SEC, MAX_ROT_PER_SEC);
  }

  @Override
  public void stop() {
    closedLoop = false;
    for (int i = 0; i < appliedVolts.length; i++) appliedVolts[i] = 0.0;
  }

  @Override
  public void setVoltage(Wheel wheel, double volts) {
    closedLoop = false;
    appliedVolts[wheel.ordinal()] = volts;
  }
}
