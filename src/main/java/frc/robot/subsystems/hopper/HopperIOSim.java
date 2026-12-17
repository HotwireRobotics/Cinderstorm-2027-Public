package frc.robot.subsystems.hopper;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.constants.Constants;

/** Simulated hopper. Also stores the fuel the intake collects and the shooter fires. */
public class HopperIOSim implements HopperIO {
  private static final DCMotor GEARBOX = DCMotor.getKrakenX60(1);

  private final DCMotorSim roller =
      new DCMotorSim(LinearSystemId.createDCMotorSystem(GEARBOX, 0.002, 1.0), GEARBOX);

  private double appliedVolts = 0.0;
  private int fuelCount = 0;

  @Override
  public void updateInputs(HopperIOInputs inputs) {
    roller.setInputVoltage(appliedVolts);
    roller.update(0.02);

    inputs.connected = true;
    inputs.velocityRotPerSec = Units.radiansToRotations(roller.getAngularVelocityRadPerSec());
    inputs.appliedVolts = appliedVolts;
    inputs.supplyCurrentAmps = Math.abs(roller.getCurrentDrawAmps());
    inputs.fuelCount = fuelCount;
  }

  @Override
  public void setPercent(double percent) {
    appliedVolts = 12.0 * percent;
  }

  @Override
  public void setFuelCount(int count) {
    fuelCount = Math.max(0, Math.min(count, Constants.Hopper.kCapacity));
  }

  public boolean isFull() {
    return fuelCount >= Constants.Hopper.kCapacity;
  }

  /** Whether the hopper is moving fuel toward the shooter. */
  public boolean isFeeding() {
    return appliedVolts > 1.0;
  }

  /** Store one fuel. Returns false if the hopper is full. */
  public boolean store() {
    if (isFull()) return false;
    fuelCount++;
    return true;
  }

  /** Remove one fuel. Returns false if the hopper is empty. */
  public boolean take() {
    if (fuelCount <= 0) return false;
    fuelCount--;
    return true;
  }
}
