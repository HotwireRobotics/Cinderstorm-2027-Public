package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Rotations;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Angle;
import frc.robot.constants.Constants;
import frc.robot.subsystems.Motor;

public class IntakeIOTalonFX implements IntakeIO {
  private final Motor rollers, left, right;

  // Wrist position control.
  private final PositionVoltage control = new PositionVoltage(Degrees.of(0));
  private final Slot0Configs slot =
      new Slot0Configs()
          .withKG(0.42)
          .withGravityType(GravityTypeValue.Arm_Cosine)
          .withKP(16)
          .withKI(0.5);

  private Angle target = Degrees.of(0);

  public IntakeIOTalonFX() {
    rollers = new Motor(Constants.MotorIDs.i_rollers, Amps.of(40));
    rollers.setDirection(InvertedValue.Clockwise_Positive, NeutralModeValue.Coast);

    left = new Motor(Constants.MotorIDs.i_wristL, Amps.of(45));
    left.setDirection(InvertedValue.CounterClockwise_Positive, NeutralModeValue.Coast);

    right = new Motor(Constants.MotorIDs.i_wristR, Amps.of(45));
    right.setDirection(InvertedValue.Clockwise_Positive, NeutralModeValue.Coast);

    // Left wrist follows the right until a position is commanded to both.
    right.setControl(control);
    right.getConfigurator().apply(slot);

    left.getConfigurator().apply(slot);
    // left.setMaster(right, false);
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    inputs.rollersConnected = rollers.isConnected();
    inputs.rollersVelocityRotPerSec = rollers.getVelocity().getValueAsDouble();
    inputs.rollersAppliedVolts = rollers.getMotorVoltage().getValueAsDouble();
    inputs.rollersSupplyCurrentAmps = rollers.getSupplyCurrent().getValueAsDouble();

    inputs.wristConnected = right.isConnected() && left.isConnected();
    inputs.wristPositionRot = right.getPosition().getValueAsDouble();
    inputs.wristTargetRot = target.in(Rotations);
    inputs.wristAppliedVolts = right.getMotorVoltage().getValueAsDouble();
    inputs.wristSupplyCurrentAmps =
        right.getSupplyCurrent().getValueAsDouble() + left.getSupplyCurrent().getValueAsDouble();
  }

  @Override
  public void setRollerPercent(double percent) {
    rollers.set(percent);
  }

  @Override
  public void setWristPosition(Angle position) {
    target = position;
    left.setControl(control.withPosition(position.minus(Degrees.of(1.8))));
    right.setControl(control.withPosition(position));
  }
}
