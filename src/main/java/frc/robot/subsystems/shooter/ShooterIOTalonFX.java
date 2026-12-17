package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.Amps;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.constants.Constants;
import frc.robot.subsystems.Motor;

public class ShooterIOTalonFX implements ShooterIO {
  // Indexed by Wheel ordinal.
  private final Motor[] motors = new Motor[3];

  private final VelocityVoltage velocityControl = new VelocityVoltage(0);
  private final VoltageOut voltageControl = new VoltageOut(0);

  public ShooterIOTalonFX() {
    Motor left = new Motor(Constants.MotorIDs.s_shooterL, Amps.of(60));
    left.setDirection(InvertedValue.CounterClockwise_Positive, NeutralModeValue.Coast);
    left.getConfigurator().apply(new Slot0Configs().withKV(0.12009).withKS(0.24998).withKP(0.8));

    Motor right = new Motor(Constants.MotorIDs.s_shooterR, Amps.of(60));
    right.setDirection(InvertedValue.Clockwise_Positive, NeutralModeValue.Coast);
    right.getConfigurator().apply(new Slot0Configs().withKV(0.11965).withKS(0.34220).withKP(0.8));

    Motor feeder = new Motor(Constants.MotorIDs.s_feeder, Amps.of(40));
    feeder.setDirection(InvertedValue.Clockwise_Positive, NeutralModeValue.Coast);
    feeder.getConfigurator().apply(new Slot0Configs().withKV(0.12009).withKS(0.24998).withKP(0.8));

    motors[Wheel.LEFT.ordinal()] = left;
    motors[Wheel.RIGHT.ordinal()] = right;
    motors[Wheel.FEEDER.ordinal()] = feeder;
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    for (int i = 0; i < motors.length; i++) {
      inputs.connected[i] = motors[i].isConnected();
      inputs.velocityRotPerSec[i] = motors[i].getVelocity().getValueAsDouble();
      inputs.appliedVolts[i] = motors[i].getMotorVoltage().getValueAsDouble();
      inputs.supplyCurrentAmps[i] = motors[i].getSupplyCurrent().getValueAsDouble();
      inputs.temperatureCelsius[i] = motors[i].getDeviceTemp().getValueAsDouble();
    }
  }

  @Override
  public void setVelocity(AngularVelocity velocity) {
    for (Motor motor : motors) motor.setControl(velocityControl.withVelocity(velocity));
  }

  @Override
  public void stop() {
    for (Motor motor : motors) motor.set(0);
  }

  @Override
  public void setVoltage(Wheel wheel, double volts) {
    motors[wheel.ordinal()].setControl(voltageControl.withOutput(volts));
  }
}
