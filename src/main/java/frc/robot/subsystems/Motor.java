package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfigurator;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Current;

/** TalonFX with a supply current limit and convenience configuration. */
public class Motor extends TalonFX {
  private final TalonFXConfigurator configurator;

  public Motor(int deviceID, Current limit) {
    super(deviceID);
    configurator = this.getConfigurator();

    CurrentLimitsConfigs current =
        new CurrentLimitsConfigs()
            .withSupplyCurrentLimit(limit.in(Amps))
            .withSupplyCurrentLimitEnable(true);
    configurator.apply(current);
  }

  /** Configure motor inversion and neutral mode. */
  public void setDirection(InvertedValue direction, NeutralModeValue neutral) {
    MotorOutputConfigs output = new MotorOutputConfigs();
    output.withNeutralMode(neutral);
    output.withInverted(direction);
    configurator.apply(output);
  }

  /** Follow the motor with the given CAN ID. */
  public void setMaster(int id, boolean aligned) {
    setControl(
        new Follower(id, aligned ? MotorAlignmentValue.Aligned : MotorAlignmentValue.Opposed));
  }

  /** Follow the given motor. */
  public void setMaster(Motor motor, boolean aligned) {
    setMaster(motor.getDeviceID(), aligned);
  }
}
