package frc.robot.subsystems.indication;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

/** USB camera stream, served at http://roboRIO-2990-frc.local:1181. Capture is currently off. */
public class Viewport extends SubsystemBase {
  private final int port;

  public Viewport(int port) {
    this.port = port;
  }
}
