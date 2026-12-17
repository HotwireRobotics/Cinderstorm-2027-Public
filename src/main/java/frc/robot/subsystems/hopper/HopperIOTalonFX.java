package frc.robot.subsystems.hopper;

import static edu.wpi.first.units.Units.Amps;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.constants.Constants;
import frc.robot.subsystems.Motor;

public class HopperIOTalonFX implements HopperIO {
  private final Motor motor;

  public HopperIOTalonFX() {
    motor = new Motor(Constants.MotorIDs.h_hopper, Amps.of(60));
    motor.setDirection(InvertedValue.Clockwise_Positive, NeutralModeValue.Coast);
  }

  @Override
  public void updateInputs(HopperIOInputs inputs) {
    inputs.connected = motor.isConnected();
    inputs.velocityRotPerSec = motor.getVelocity().getValueAsDouble();
    inputs.appliedVolts = motor.getMotorVoltage().getValueAsDouble();
    inputs.supplyCurrentAmps = motor.getSupplyCurrent().getValueAsDouble();
    inputs.temperatureCelsius = motor.getDeviceTemp().getValueAsDouble();
  }

  @Override
  public void setPercent(double percent) {
    motor.set(percent);
  }
}
