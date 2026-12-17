package frc.robot.commands;

import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.constants.Constants;
import frc.robot.constants.Field;
import java.util.Optional;

/** Heading goals the drivetrain can hold while translating. Directions are alliance-relative. */
public enum Orientation {
  /** Front, where the shooter fires, toward our hub, or a passing corner from the neutral zone. */
  HUB,
  /** Front away from our driver station. */
  DOWNFIELD,
  /** Front toward our driver station. */
  DRIVER_STATION,
  /** Front toward the left wall, as seen from our driver station. */
  LEFT,
  /** Front toward the right wall, as seen from our driver station. */
  RIGHT;

  /** The field heading that satisfies this goal from the given robot pose. */
  public Rotation2d target(Pose2d robot) {
    if (this == HUB) {
      return aimPoint(robot).minus(robot.getTranslation()).getAngle();
    }

    Rotation2d blue =
        switch (this) {
          case DOWNFIELD -> Rotation2d.kZero;
          case DRIVER_STATION -> Rotation2d.k180deg;
          case LEFT -> Rotation2d.kCCW_90deg;
          default -> Rotation2d.kCW_90deg;
        };
    boolean red = DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red;
    return red ? blue.rotateBy(Rotation2d.k180deg) : blue;
  }

  /**
   * Where the shooter aims from the given pose. In the neutral zone, fuel is passed to the corner
   * of our alliance zone on the robot's side of the field; otherwise, our hub.
   */
  public static Translation2d aimPoint(Pose2d robot) {
    // Work in our alliance's frame: x grows downfield, y < center is the right side.
    Pose2d ours = Constants.allianceRelative(robot);
    double x = ours.getX();
    boolean neutral =
        x >= Field.XLines.neutralZoneNear.in(Meters) && x <= Field.XLines.neutralZoneFar.in(Meters);
    if (!neutral) return Constants.Poses.hub.getPose().getTranslation();

    boolean right = ours.getY() < Field.YLines.center.in(Meters);
    return (right ? Constants.Poses.rightCorner : Constants.Poses.leftCorner)
        .getPose()
        .getTranslation();
  }

  /** Map a d-pad angle to a direction. Diagonals and release map to nothing. */
  public static Optional<Orientation> fromPOV(int pov) {
    return switch (pov) {
      case 0 -> Optional.of(DOWNFIELD);
      case 90 -> Optional.of(RIGHT);
      case 180 -> Optional.of(DRIVER_STATION);
      case 270 -> Optional.of(LEFT);
      default -> Optional.empty();
    };
  }
}
