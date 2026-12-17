package frc.robot.simulation;

import static edu.wpi.first.units.Units.Radians;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.units.measure.Angle;
import org.littletonrobotics.junction.Logger;

/** Posts the 3D robot pose and mechanism component poses to AdvantageScope. */
public final class Visualizer {
  // Intake pivot, relative to the robot origin.
  private static final double INTAKE_X = 0.1958;
  private static final double INTAKE_Z = 0.21;

  private Visualizer() {}

  public static void update(Pose3d robot, Angle wrist) {
    Logger.recordOutput("Simulation/RobotPose3d", robot);
    Logger.recordOutput("ZeroedComponentPoses", new Pose3d[] {new Pose3d()});
    Logger.recordOutput(
        "Components/Intake",
        new Pose3d[] {
          new Pose3d(INTAKE_X, 0.0, INTAKE_Z, new Rotation3d(0.0, -wrist.in(Radians), 0.0))
        });
  }
}
