package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Rotations;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.simulation.FuelField;
import frc.robot.subsystems.drive.ChassisSim;
import frc.robot.subsystems.hopper.HopperIOSim;
import org.littletonrobotics.junction.Logger;

/** Simulated intake. Collects fuel from the field into the simulated hopper. */
public class IntakeIOSim implements IntakeIO {
  private static final DCMotor GEARBOX = DCMotor.getKrakenX60(1);

  // Fraction of the remaining wrist error closed each loop.
  private static final double WRIST_RESPONSE = 0.1;

  // Fuel is only collected with the wrist down.
  private static final Angle INTAKE_TOLERANCE = Degrees.of(3);

  // Robot-relative collection area in front of the bumper.
  public static final Distance AREA_X_MIN = Inches.of(17.5);
  public static final Distance AREA_X_MAX = Inches.of(24.118);
  public static final Distance AREA_Y_MIN = Inches.of(-14.5);
  public static final Distance AREA_Y_MAX = Inches.of(15.5);

  // Arm pivots at the front bumper.
  private static final double BUMPER_FRONT = Inches.of(17).in(Meters);
  private static final double ARM_LENGTH = AREA_X_MAX.in(Meters) - BUMPER_FRONT;

  // Below this angle the arm is part of the robot's collider.
  private static final Angle RIGID_ANGLE = Degrees.of(30);

  private final ChassisSim chassis;

  private final DCMotorSim rollers =
      new DCMotorSim(LinearSystemId.createDCMotorSystem(GEARBOX, 0.001, 1.0), GEARBOX);

  private double rollerVolts = 0.0;
  private double wristRot = 0.0;
  private double wristTargetRot = 0.0;

  public IntakeIOSim(HopperIOSim hopper, ChassisSim chassis) {
    this.chassis = chassis;
    FuelField.get()
        .registerIntake(
            AREA_X_MIN,
            AREA_X_MAX,
            AREA_Y_MIN,
            AREA_Y_MAX,
            () ->
                rollerVolts > 1.0
                    && Math.abs(wristRot) <= INTAKE_TOLERANCE.in(Rotations)
                    && !hopper.isFull(),
            hopper::store);
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    rollers.setInputVoltage(rollerVolts);
    rollers.update(0.02);

    stepWrist();

    inputs.rollersConnected = true;
    inputs.rollersVelocityRotPerSec = Units.radiansToRotations(rollers.getAngularVelocityRadPerSec());
    inputs.rollersAppliedVolts = rollerVolts;
    inputs.rollersSupplyCurrentAmps = Math.abs(rollers.getCurrentDrawAmps());

    inputs.wristConnected = true;
    inputs.wristPositionRot = wristRot;
    inputs.wristTargetRot = wristTargetRot;
  }

  /** Move the wrist toward its target without extending into obstacles. */
  private void stepWrist() {
    double next = wristRot + (wristTargetRot - wristRot) * WRIST_RESPONSE;
    if (chassis == null) {
      wristRot = next;
      Logger.recordOutput("Simulation/Intake/Obstructed", false);
      Logger.recordOutput("Simulation/Intake/Rigid", false);
      return;
    }

    boolean rigid = wristRot <= RIGID_ANGLE.in(Rotations);
    double current = reach(wristRot);
    double desired = reach(next);
    double free = chassis.intakeClearance(Math.max(current, desired));

    double allowed;
    if (rigid) {
      allowed = desired > current ? Math.max(current, Math.min(desired, free)) : desired;
    } else {
      allowed = Math.min(desired, free);
    }
    wristRot = allowed < desired - 1e-6 ? wristFor(allowed) : next;

    rigid = wristRot <= RIGID_ANGLE.in(Rotations);
    chassis.setIntakeReach(rigid ? reach(wristRot) : 0.0);
    Logger.recordOutput("Simulation/Intake/Obstructed", allowed < desired - 1e-6);
    Logger.recordOutput("Simulation/Intake/Rigid", rigid);
  }

  /** How far the arm reaches past the front bumper at a wrist position. */
  private static double reach(double wristRotations) {
    double angle = MathUtil.clamp(Units.rotationsToRadians(wristRotations), 0.0, Math.PI / 2);
    return ARM_LENGTH * Math.cos(angle);
  }

  /** Wrist position that reaches a distance past the front bumper. */
  private static double wristFor(double reach) {
    return Units.radiansToRotations(Math.acos(MathUtil.clamp(reach / ARM_LENGTH, 0.0, 1.0)));
  }

  @Override
  public void setRollerPercent(double percent) {
    rollerVolts = 12.0 * percent;
  }

  @Override
  public void setWristPosition(Angle position) {
    wristTargetRot = position.in(Rotations);
  }
}
