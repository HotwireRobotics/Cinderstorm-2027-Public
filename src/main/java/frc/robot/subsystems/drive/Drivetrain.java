package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.constants.Constants.Mode;
import frc.robot.constants.Field;
import frc.robot.generated.TunerConstants;
import frc.robot.simulation.FuelField;
import java.util.List;
import org.littletonrobotics.junction.Logger;

/** Robot drivetrain. Adds field region tracking and simulated chassis physics to {@link Drive}. */
public class Drivetrain extends Drive {
  /** Alliance-relative depth into the field, from our driver station outward. */
  public enum Zone {
    ALLIANCE,
    ALLIANCE_CROSSING,
    NEUTRAL,
    OPPOSING_CROSSING,
    OPPOSING
  }

  /** Alliance-relative lane across the field, as seen from our driver station. */
  public enum Lane {
    RIGHT_TRENCH,
    RIGHT_BUMP,
    HUB,
    LEFT_BUMP,
    LEFT_TRENCH
  }

  public record Region(Zone zone, Lane lane) {}

  // Commands slower than these are treated as zero so the robot settles instead of creeping.
  private static final double MIN_LINEAR_SPEED = 0.05; // m/s
  private static final double MIN_ANGULAR_SPEED = 0.05; // rad/s

  private final ChassisSim chassis;
  private Region region;

  public Drivetrain(Mode mode) {
    super(gyroIO(mode), moduleIOs(mode));

    if (mode == Mode.SIM) {
      chassis = new ChassisSim();
      FuelField.registerRobot(this::getPose, this::getFieldSpeeds);
    } else {
      chassis = null;
    }

    region = locate(getPose());
  }

  private static GyroIO gyroIO(Mode mode) {
    return switch (mode) {
      case REAL -> new GyroIOPigeon2();
      default ->   new GyroIO()     {};
    };
  }

  private static ModuleIO[] moduleIOs(Mode mode) {
    return switch (mode) {
      case REAL ->
          new ModuleIO[] {
            new ModuleIOTalonFX(TunerConstants.FrontLeft),
            new ModuleIOTalonFX(TunerConstants.FrontRight),
            new ModuleIOTalonFX(TunerConstants.BackLeft),
            new ModuleIOTalonFX(TunerConstants.BackRight)
          };
      case SIM ->
          new ModuleIO[] {
            new ModuleIOSim(TunerConstants.FrontLeft),
            new ModuleIOSim(TunerConstants.FrontRight),
            new ModuleIOSim(TunerConstants.BackLeft),
            new ModuleIOSim(TunerConstants.BackRight)
          };
      default ->
          new ModuleIO[] {new ModuleIO() {}, new ModuleIO() {}, new ModuleIO() {}, new ModuleIO() {}};
    };
  }

  @Override
  public void periodic() {
    super.periodic();

    region = locate(getPose());
    Logger.recordOutput("Drive/Region/Zone", region.zone().name());
    Logger.recordOutput("Drive/Region/Lane", region.lane().name());
  }

  @Override
  public void simulationPeriodic() {
    if (chassis == null) return;
    chassis.update(getPose(), getFieldSpeeds(), this::setPose);
  }

  /** Runs the drive at the desired robot-relative velocity, zeroing negligible components. */
  @Override
  public void runVelocity(ChassisSpeeds speeds) {
    boolean translating =
        Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond) >= MIN_LINEAR_SPEED;
    boolean rotating = Math.abs(speeds.omegaRadiansPerSecond) >= MIN_ANGULAR_SPEED;

    super.runVelocity(
        new ChassisSpeeds(
            translating ? speeds.vxMetersPerSecond : 0.0,
            translating ? speeds.vyMetersPerSecond : 0.0,
            rotating ? speeds.omegaRadiansPerSecond : 0.0));
  }

  /** Simulated chassis physics, or null when not simulating. */
  public ChassisSim getChassisSim() {
    return chassis;
  }

  /** Field-relative chassis speeds. */
  public ChassisSpeeds getFieldSpeeds() {
    return ChassisSpeeds.fromRobotRelativeSpeeds(getChassisSpeeds(), getRotation());
  }

  /** 3D pose, including terrain tilt in simulation. */
  public Pose3d getPose3d() {
    return chassis != null ? chassis.getPose3d(getPose()) : new Pose3d(getPose());
  }

  public Region getRegion() {
    return region;
  }

  public Zone getZone() {
    return region.zone();
  }

  public Lane getLane() {
    return region.lane();
  }

  public boolean isIn(Zone... zones) {
    return List.of(zones).contains(region.zone());
  }

  public boolean isIn(Lane... lanes) {
    return List.of(lanes).contains(region.lane());
  }

  /** Active while the robot is in any of the given zones. */
  public Trigger inZone(Zone... zones) {
    return new Trigger(() -> isIn(zones));
  }

  /** Active while the robot is in any of the given lanes. */
  public Trigger inLane(Lane... lanes) {
    return new Trigger(() -> isIn(lanes));
  }

  /** Classify a blue-origin pose into an alliance-relative region. */
  public static Region locate(Pose2d pose) {
    double length = Field.length.in(Meters);
    double width = Field.width.in(Meters);

    // The field is rotationally symmetric, so flip red poses onto the blue side.
    boolean red = DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red;
    double x = red ? length - pose.getX() : pose.getX();
    double y = red ? width - pose.getY() : pose.getY();

    double near = Field.XLines.allianceZone.in(Meters);
    double far = near + Field.Hub.width.in(Meters);

    Zone zone;
    if (x < near) zone = Zone.ALLIANCE;
    else if (x < far) zone = Zone.ALLIANCE_CROSSING;
    else if (x <= length - far) zone = Zone.NEUTRAL;
    else if (x <= length - near) zone = Zone.OPPOSING_CROSSING;
    else zone = Zone.OPPOSING;

    Lane lane;
    if (y < Field.YLines.rightBumpEnd.in(Meters)) lane = Lane.RIGHT_TRENCH;
    else if (y < Field.YLines.rightBumpStart.in(Meters)) lane = Lane.RIGHT_BUMP;
    else if (y < Field.YLines.leftBumpEnd.in(Meters)) lane = Lane.HUB;
    else if (y < Field.YLines.leftBumpStart.in(Meters)) lane = Lane.LEFT_BUMP;
    else lane = Lane.LEFT_TRENCH;

    return new Region(zone, lane);
  }
}
