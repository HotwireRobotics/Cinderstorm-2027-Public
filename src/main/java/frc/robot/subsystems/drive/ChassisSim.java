package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.constants.Field;
import frc.robot.subsystems.intake.IntakeIOSim;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;
import org.littletonrobotics.junction.Logger;

/**
 * Simulated chassis physics. Keeps the robot's bumpers, and the intake once it is deployed, inside
 * the field and out of the hubs, trench blocks and tower poles, and tilts the robot over the bumps and depots to
 * produce a 3D pose.
 */
public class ChassisSim {
  private static final double DT = 0.02;
  private static final double GRAVITY = 9.81;

  // Field geometry, matching the fuel simulation.
  private static final double FIELD_LENGTH = 16.51;
  private static final double FIELD_WIDTH = 8.04;
  private static final double HUB_X = 4.61;
  private static final double HUB_SIDE = 1.2;
  private static final double BUMP_ENTRY_X = 3.96;
  private static final double BUMP_PEAK_X = 4.61;
  private static final double BUMP_EXIT_X = 5.18;
  private static final double BUMP_HEIGHT = 0.165;
  private static final double BUMP_LOW_Y_MIN = 1.57;
  private static final double BUMP_LOW_Y_MAX = FIELD_WIDTH / 2.0 - 0.60;
  private static final double BUMP_HIGH_Y_MIN = FIELD_WIDTH / 2.0 + 0.60;
  private static final double BUMP_HIGH_Y_MAX = FIELD_WIDTH - 1.57;
  private static final double TRENCH_WIDTH = 1.265;
  private static final double TRENCH_BLOCK_WIDTH = 0.305;
  private static final double DEPOT_DEPTH = Inches.of(27).in(Meters);
  private static final double DEPOT_Y_MIN = FIELD_WIDTH / 2.0 + Inches.of(75.93 - 21).in(Meters);
  private static final double DEPOT_Y_MAX = FIELD_WIDTH / 2.0 + Inches.of(75.93 + 21).in(Meters);
  private static final double DEPOT_HEIGHT = Inches.of(1.125).in(Meters);
  private static final double DEPOT_RAMP = Inches.of(2).in(Meters);
  private static final double POLE_SIZE = Inches.of(2).in(Meters);
  private static final double POLE_FRONT_X = Field.Tower.frontFaceX.in(Meters);
  private static final double POLE_INNER_HALF_GAP = Field.Tower.innerOpeningWidth.in(Meters) / 2.0;
  private static final double TOWER_Y = Field.Tower.centerPoint.getY();

  // Robot body.
  private static final double HALF_LENGTH = Inches.of(34).in(Meters) / 2.0;
  private static final double HALF_WIDTH = Inches.of(34).in(Meters) / 2.0;
  private static final Box BUMPERS = new Box(-HALF_LENGTH, -HALF_WIDTH, HALF_LENGTH, HALF_WIDTH);
  private static final double INTAKE_Y_MIN = IntakeIOSim.AREA_Y_MIN.in(Meters);
  private static final double INTAKE_Y_MAX = IntakeIOSim.AREA_Y_MAX.in(Meters);
  private static final double MASS_KG = 105.0 * 0.45359237;
  private static final double MOI_KG_M2 = 6.883;

  // Collision yaw. Wheel scrub absorbs most of the contact torque, and what remains decays quickly.
  private static final double WHEEL_SCRUB_TRANSFER = 0.3;
  private static final double MAX_COLLISION_YAW_RATE = 0.75; // rad/s
  private static final double COLLISION_YAW_DECAY_SECONDS = 0.15;

  // Grounded, the rigid chassis takes the terrain's slope. Load transfer and impacts rock it on a
  // damped spring around that.
  private static final double MAX_TILT = Math.toRadians(24);
  private static final double TILT_STIFFNESS = 50.0;
  private static final double TILT_DAMPING = 11.0;
  private static final double INERTIAL_TILT_PER_G = 0.05; // rad
  private static final double MAX_INERTIAL_TILT = 0.05; // rad
  private static final double COLLISION_TILT_GAIN = 0.02; // rad/s per m/s of impact
  private static final double MAX_COLLISION_TILT_RATE = 0.3; // rad/s

  private static final Rect[] OBSTACLES = {
    // Hubs.
    new Rect(HUB_X - HUB_SIDE / 2, FIELD_WIDTH / 2 - HUB_SIDE / 2, HUB_X + HUB_SIDE / 2, FIELD_WIDTH / 2 + HUB_SIDE / 2),
    new Rect(
        FIELD_LENGTH - HUB_X - HUB_SIDE / 2,
        FIELD_WIDTH / 2 - HUB_SIDE / 2,
        FIELD_LENGTH - HUB_X + HUB_SIDE / 2,
        FIELD_WIDTH / 2 + HUB_SIDE / 2),
    // Trench blocks.
    new Rect(BUMP_ENTRY_X, TRENCH_WIDTH, BUMP_EXIT_X, TRENCH_WIDTH + TRENCH_BLOCK_WIDTH),
    new Rect(BUMP_ENTRY_X, FIELD_WIDTH - 1.57, BUMP_EXIT_X, FIELD_WIDTH - 1.57 + TRENCH_BLOCK_WIDTH),
    new Rect(
        FIELD_LENGTH - BUMP_EXIT_X,
        TRENCH_WIDTH,
        FIELD_LENGTH - BUMP_ENTRY_X,
        TRENCH_WIDTH + TRENCH_BLOCK_WIDTH),
    new Rect(
        FIELD_LENGTH - BUMP_EXIT_X,
        FIELD_WIDTH - 1.57,
        FIELD_LENGTH - BUMP_ENTRY_X,
        FIELD_WIDTH - 1.57 + TRENCH_BLOCK_WIDTH),
    // Tower poles.
    pole(TOWER_Y + POLE_INNER_HALF_GAP, false),
    pole(TOWER_Y - POLE_INNER_HALF_GAP - POLE_SIZE, false),
    pole(TOWER_Y + POLE_INNER_HALF_GAP, true),
    pole(TOWER_Y - POLE_INNER_HALF_GAP - POLE_SIZE, true)
  };

  /** A blue tower pole whose low-y edge is at {@code yMin}, or its red counterpart. */
  private static Rect pole(double yMin, boolean red) {
    Rect blue = new Rect(POLE_FRONT_X - POLE_SIZE, yMin, POLE_FRONT_X, yMin + POLE_SIZE);
    if (!red) return blue;
    return new Rect(
        FIELD_LENGTH - blue.xMax(), FIELD_WIDTH - blue.yMax(), FIELD_LENGTH - blue.xMin(), FIELD_WIDTH - blue.yMin());
  }

  private final boolean logged;
  private Pose2d lastPose = null;
  private double intakeReach = 0.0;
  private ChassisSpeeds previousSpeeds = new ChassisSpeeds();
  private double collisionYawRate = 0.0;
  private double terrainPitch = 0.0;
  private double terrainRoll = 0.0;
  private double pitch = 0.0;
  private double roll = 0.0;
  private double rockPitch = 0.0;
  private double rockRoll = 0.0;
  private double pitchRate = 0.0;
  private double rollRate = 0.0;
  private double height = 0.0;
  private double verticalVelocity = 0.0;

  public ChassisSim() {
    this(true);
  }

  /** @param logged whether to publish collision and tilt telemetry */
  public ChassisSim(boolean logged) {
    this.logged = logged;
  }

  /**
   * Step the physics. Pushes the robot out of anything it overlaps, resetting the pose through
   * {@code poseSetter} when it moves.
   *
   * @param speeds field-relative chassis speeds
   */
  public void update(Pose2d pose, ChassisSpeeds speeds, Consumer<Pose2d> poseSetter) {
    Translation2d center = pose.getTranslation();
    Rotation2d heading = pose.getRotation();

    List<Contact> contacts = new ArrayList<>();
    for (int pass = 0; pass < 4; pass++) {
      Contact contact = deepestContact(center, heading);
      if (contact == null) break;
      center = center.plus(contact.normal.times(contact.depth));
      contacts.add(contact);
    }

    double impactSpeed = 0.0;
    for (Contact contact : contacts) {
      impactSpeed = Math.max(impactSpeed, applyImpulse(contact, pose.getTranslation(), speeds, heading));
    }

    collisionYawRate =
        MathUtil.clamp(collisionYawRate, -MAX_COLLISION_YAW_RATE, MAX_COLLISION_YAW_RATE);
    double yawStep = collisionYawRate * DT;
    collisionYawRate *= Math.exp(-DT / COLLISION_YAW_DECAY_SECONDS);

    if (!contacts.isEmpty() || Math.abs(yawStep) > 1e-6) {
      poseSetter.accept(new Pose2d(center, heading.plus(new Rotation2d(yawStep))));
    }

    lastPose = new Pose2d(center, heading);
    updateTilt(lastPose, speeds);
    previousSpeeds = speeds;

    if (!logged) return;
    Logger.recordOutput("Simulation/RobotCollision/Contact", !contacts.isEmpty());
    Logger.recordOutput("Simulation/RobotCollision/ImpactSpeedMps", impactSpeed);
    Logger.recordOutput("Simulation/RobotCollision/YawRateRadPerSec", collisionYawRate);
    Logger.recordOutput("Simulation/RobotPhysics/PitchDeg", Math.toDegrees(pitch));
    Logger.recordOutput("Simulation/RobotPhysics/RollDeg", Math.toDegrees(roll));
    Logger.recordOutput("Simulation/RobotPhysics/HeightMeters", height);
    Logger.recordOutput("Simulation/RobotPhysics/OnBump", terrainHeight(center) > 1e-3);
    Logger.recordOutput("Simulation/RobotCollision/IntakeReachMeters", intakeReach);
  }

  /**
   * Make the intake a rigid part of the bumpers, extending {@code reach} meters past the front
   * bumper. Zero removes it.
   */
  public void setIntakeReach(double reach) {
    intakeReach = Math.max(0.0, reach);
  }

  /**
   * The farthest, up to {@code maxReach} meters past the front bumper, the intake can extend from
   * the current pose without overlapping a wall or obstacle.
   */
  public double intakeClearance(double maxReach) {
    if (lastPose == null || maxReach <= 0) return maxReach;
    Translation2d center = lastPose.getTranslation();
    Rotation2d heading = lastPose.getRotation();
    if (deepestContact(center, heading, intakeBox(maxReach)) == null) return maxReach;

    double free = 0.0;
    double blocked = maxReach;
    for (int i = 0; i < 12; i++) {
      double mid = (free + blocked) / 2;
      if (deepestContact(center, heading, intakeBox(mid)) == null) free = mid;
      else blocked = mid;
    }
    return free;
  }

  /** Whether a point is inside the field and at least {@code margin} from every obstacle. */
  public static boolean isClear(double x, double y, double margin) {
    if (x <= margin || x >= FIELD_LENGTH - margin || y <= margin || y >= FIELD_WIDTH - margin) {
      return false;
    }
    for (Rect rect : OBSTACLES) {
      if (x > rect.xMin - margin && x < rect.xMax + margin && y > rect.yMin - margin && y < rect.yMax + margin) {
        return false;
      }
    }
    return true;
  }

  /**
   * The shortest translation that moves robot {@code a} out of robot {@code b}, or null if their
   * bumpers don't overlap.
   */
  public static Translation2d separation(Pose2d a, Pose2d b) {
    Translation2d offset = a.getTranslation().minus(b.getTranslation());
    Rotation2d ha = a.getRotation();
    Rotation2d hb = b.getRotation();
    Translation2d[] axes = {
      new Translation2d(ha.getCos(), ha.getSin()),
      new Translation2d(-ha.getSin(), ha.getCos()),
      new Translation2d(hb.getCos(), hb.getSin()),
      new Translation2d(-hb.getSin(), hb.getCos())
    };

    Translation2d best = null;
    double bestOverlap = Double.POSITIVE_INFINITY;
    for (Translation2d axis : axes) {
      double overlap = extent(ha, axis) + extent(hb, axis) - Math.abs(offset.dot(axis));
      if (overlap <= 0) return null;
      if (overlap < bestOverlap) {
        bestOverlap = overlap;
        best = offset.dot(axis) >= 0 ? axis : axis.unaryMinus();
      }
    }
    return best.times(bestOverlap);
  }

  /** Half the bumpers' projected length onto a unit axis. */
  private static double extent(Rotation2d heading, Translation2d axis) {
    return HALF_LENGTH * Math.abs(heading.getCos() * axis.getX() + heading.getSin() * axis.getY())
        + HALF_WIDTH * Math.abs(-heading.getSin() * axis.getX() + heading.getCos() * axis.getY());
  }

  private static Box intakeBox(double reach) {
    return new Box(HALF_LENGTH, INTAKE_Y_MIN, HALF_LENGTH + reach, INTAKE_Y_MAX);
  }

  /** 3D pose composed from the 2D pose plus simulated terrain tilt and height. */
  public Pose3d getPose3d(Pose2d pose) {
    return new Pose3d(
        pose.getX(), pose.getY(), height, new Rotation3d(roll, pitch, pose.getRotation().getRadians()));
  }

  /**
   * Turn a contact into angular and tilt impulses. The pose correction already removed the motion
   * into the surface, so the collision is treated as fully inelastic.
   *
   * @return speed into the surface at the contact point
   */
  private double applyImpulse(
      Contact contact, Translation2d center, ChassisSpeeds speeds, Rotation2d heading) {
    Translation2d r = contact.point.minus(center);
    double omega = speeds.omegaRadiansPerSecond;
    Translation2d pointVelocity =
        new Translation2d(
            speeds.vxMetersPerSecond - omega * r.getY(), speeds.vyMetersPerSecond + omega * r.getX());
    double speedIntoSurface = -pointVelocity.dot(contact.normal);
    if (speedIntoSurface <= 0) return 0.0;

    // Torque from the normal impulse about the robot center. Flush contacts have no lever arm.
    double impulse = MASS_KG * speedIntoSurface;
    double lever = r.getX() * contact.normal.getY() - r.getY() * contact.normal.getX();
    collisionYawRate += WHEEL_SCRUB_TRANSFER * lever * impulse / MOI_KG_M2;

    // Rock the chassis away from the surface.
    double longitudinal = contact.normal.getX() * heading.getCos() + contact.normal.getY() * heading.getSin();
    double lateral = -contact.normal.getX() * heading.getSin() + contact.normal.getY() * heading.getCos();
    double tiltImpulse = speedIntoSurface * COLLISION_TILT_GAIN;
    pitchRate =
        MathUtil.clamp(
            pitchRate - longitudinal * tiltImpulse, -MAX_COLLISION_TILT_RATE, MAX_COLLISION_TILT_RATE);
    rollRate =
        MathUtil.clamp(
            rollRate + lateral * tiltImpulse, -MAX_COLLISION_TILT_RATE, MAX_COLLISION_TILT_RATE);

    return speedIntoSurface;
  }

  /** The deepest overlap between the bumpers or rigid intake and the field, if any. */
  private Contact deepestContact(Translation2d center, Rotation2d heading) {
    Contact deepest = deepestContact(center, heading, BUMPERS);
    if (intakeReach > 1e-4) {
      deepest = deeper(deepest, deepestContact(center, heading, intakeBox(intakeReach)));
    }
    return deepest;
  }

  /** The deepest overlap between a robot-frame box and the field walls or obstacles, if any. */
  private static Contact deepestContact(Translation2d center, Rotation2d heading, Box box) {
    Translation2d[] corners = box.corners(center, heading);
    Contact deepest = null;

    // Field walls as half-planes.
    deepest = deeper(deepest, wallContact(corners, new Translation2d(1, 0), 0.0));
    deepest = deeper(deepest, wallContact(corners, new Translation2d(-1, 0), -FIELD_LENGTH));
    deepest = deeper(deepest, wallContact(corners, new Translation2d(0, 1), 0.0));
    deepest = deeper(deepest, wallContact(corners, new Translation2d(0, -1), -FIELD_WIDTH));

    for (Rect rect : OBSTACLES) {
      deepest = deeper(deepest, rectContact(center, heading, box, corners, rect));
    }
    return deepest;
  }

  /** Overlap with the half-plane {@code normal · p >= offset}. */
  private static Contact wallContact(Translation2d[] corners, Translation2d normal, double offset) {
    double depth = 0.0;
    for (Translation2d corner : corners) {
      depth = Math.max(depth, offset - corner.dot(normal));
    }
    if (depth <= 1e-9) return null;
    return new Contact(normal, depth, contactPoint(corners, normal));
  }

  /** Separating-axis overlap between a rotated robot-frame box and an axis-aligned obstacle. */
  private static Contact rectContact(
      Translation2d center, Rotation2d heading, Box box, Translation2d[] corners, Rect rect) {
    Translation2d rectCenter = new Translation2d((rect.xMin + rect.xMax) / 2, (rect.yMin + rect.yMax) / 2);
    double rectHalfX = (rect.xMax - rect.xMin) / 2;
    double rectHalfY = (rect.yMax - rect.yMin) / 2;
    Translation2d forward = new Translation2d(heading.getCos(), heading.getSin());
    Translation2d left = new Translation2d(-heading.getSin(), heading.getCos());
    Translation2d boxCenter =
        center.plus(
            new Translation2d((box.xMin + box.xMax) / 2, (box.yMin + box.yMax) / 2).rotateBy(heading));
    double halfLength = (box.xMax - box.xMin) / 2;
    double halfWidth = (box.yMax - box.yMin) / 2;
    Translation2d offset = boxCenter.minus(rectCenter);

    Translation2d[] axes = {new Translation2d(1, 0), new Translation2d(0, 1), forward, left};
    Translation2d bestAxis = null;
    double bestOverlap = Double.POSITIVE_INFINITY;
    for (Translation2d axis : axes) {
      double robotExtent =
          halfLength * Math.abs(forward.dot(axis)) + halfWidth * Math.abs(left.dot(axis));
      double rectExtent = rectHalfX * Math.abs(axis.getX()) + rectHalfY * Math.abs(axis.getY());
      double separation = offset.dot(axis);
      double overlap = robotExtent + rectExtent - Math.abs(separation);
      if (overlap <= 0) return null;
      if (overlap < bestOverlap) {
        bestOverlap = overlap;
        bestAxis = separation >= 0 ? axis : axis.unaryMinus();
      }
    }
    return new Contact(bestAxis, bestOverlap, contactPoint(corners, bestAxis));
  }

  /** The bumper point leading into the surface; flush contacts average to the edge midpoint. */
  private static Translation2d contactPoint(Translation2d[] corners, Translation2d normal) {
    double min = Double.POSITIVE_INFINITY;
    for (Translation2d corner : corners) min = Math.min(min, corner.dot(normal));

    Translation2d sum = Translation2d.kZero;
    int count = 0;
    for (Translation2d corner : corners) {
      if (corner.dot(normal) - min < 0.02) {
        sum = sum.plus(corner);
        count++;
      }
    }
    return sum.div(count);
  }

  private static Contact deeper(Contact a, Contact b) {
    if (a == null) return b;
    if (b == null) return a;
    return b.depth > a.depth ? b : a;
  }

  /** Follow the terrain under the wheels, with load transfer from acceleration. */
  private void updateTilt(Pose2d pose, ChassisSpeeds speeds) {
    Translation2d[] modules = Drive.getModuleTranslations();
    double[] wheel = new double[4];
    for (int i = 0; i < 4; i++) {
      wheel[i] = terrainHeight(pose.getTranslation().plus(modules[i].rotateBy(pose.getRotation())));
    }
    // FL, FR, BL, BR
    double front = (wheel[0] + wheel[1]) / 2;
    double rear = (wheel[2] + wheel[3]) / 2;
    double leftSide = (wheel[0] + wheel[2]) / 2;
    double rightSide = (wheel[1] + wheel[3]) / 2;
    double wheelbase = modules[0].getX() - modules[2].getX();
    double trackwidth = modules[0].getY() - modules[1].getY();
    double support = (front + rear) / 2;

    // Ride on the terrain; leave it only by falling, never by being launched.
    if (height <= support) {
      height = support;
      verticalVelocity = 0.0;
    } else {
      verticalVelocity -= GRAVITY * DT;
      height += verticalVelocity * DT;
      if (height <= support) {
        height = support;
        verticalVelocity = 0.0;
      }
    }
    boolean airborne = height > support + 1e-3;

    double ax = (speeds.vxMetersPerSecond - previousSpeeds.vxMetersPerSecond) / DT;
    double ay = (speeds.vyMetersPerSecond - previousSpeeds.vyMetersPerSecond) / DT;
    double cos = pose.getRotation().getCos();
    double sin = pose.getRotation().getSin();
    double longitudinalAccel = ax * cos + ay * sin;
    double lateralAccel = -ax * sin + ay * cos;

    // Airborne, the chassis keeps the attitude it left the terrain with.
    if (!airborne) {
      terrainPitch = -Math.atan2(front - rear, wheelbase);
      terrainRoll = Math.atan2(leftSide - rightSide, trackwidth);
    }

    double rockPitchTarget =
        MathUtil.clamp(
            -longitudinalAccel / GRAVITY * INERTIAL_TILT_PER_G, -MAX_INERTIAL_TILT, MAX_INERTIAL_TILT);
    double rockRollTarget =
        MathUtil.clamp(
            lateralAccel / GRAVITY * INERTIAL_TILT_PER_G, -MAX_INERTIAL_TILT, MAX_INERTIAL_TILT);
    pitchRate += (TILT_STIFFNESS * (rockPitchTarget - rockPitch) - TILT_DAMPING * pitchRate) * DT;
    rollRate += (TILT_STIFFNESS * (rockRollTarget - rockRoll) - TILT_DAMPING * rollRate) * DT;
    rockPitch += pitchRate * DT;
    rockRoll += rollRate * DT;

    pitch = MathUtil.clamp(terrainPitch + rockPitch, -MAX_TILT, MAX_TILT);
    roll = MathUtil.clamp(terrainRoll + rockRoll, -MAX_TILT, MAX_TILT);
  }

  /** Terrain height: triangular bumps in the bump lanes, low depots, flat everywhere else. */
  private static double terrainHeight(Translation2d point) {
    double x = point.getX();
    double y = point.getY();
    double depot = Math.max(depotHeight(x, y), depotHeight(FIELD_LENGTH - x, FIELD_WIDTH - y));
    boolean inLane =
        (y >= BUMP_LOW_Y_MIN && y <= BUMP_LOW_Y_MAX) || (y >= BUMP_HIGH_Y_MIN && y <= BUMP_HIGH_Y_MAX);
    if (!inLane) return depot;

    double blue = triangularBump(x, BUMP_ENTRY_X, BUMP_PEAK_X, BUMP_EXIT_X);
    double red =
        triangularBump(
            x, FIELD_LENGTH - BUMP_EXIT_X, FIELD_LENGTH - BUMP_PEAK_X, FIELD_LENGTH - BUMP_ENTRY_X);
    return Math.max(depot, Math.max(blue, red));
  }

  /** Blue depot: a low plateau against the alliance wall, ramped on its open edges. */
  private static double depotHeight(double x, double y) {
    double inset = Math.min(DEPOT_DEPTH - x, Math.min(y - DEPOT_Y_MIN, DEPOT_Y_MAX - y));
    if (x < 0 || inset <= 0) return 0.0;
    return DEPOT_HEIGHT * Math.min(1.0, inset / DEPOT_RAMP);
  }

  private static double triangularBump(double x, double start, double peak, double end) {
    if (x <= start || x >= end) return 0.0;
    if (x < peak) return BUMP_HEIGHT * (x - start) / (peak - start);
    return BUMP_HEIGHT * (end - x) / (end - peak);
  }

  /** Penetration along {@code normal} (pointing out of the surface) at {@code point}. */
  private record Contact(Translation2d normal, double depth, Translation2d point) {}

  /** Rectangle in the robot frame: x forward, y left. */
  private record Box(double xMin, double yMin, double xMax, double yMax) {
    Translation2d[] corners(Translation2d center, Rotation2d heading) {
      return new Translation2d[] {
        center.plus(new Translation2d(xMax, yMax).rotateBy(heading)),
        center.plus(new Translation2d(xMax, yMin).rotateBy(heading)),
        center.plus(new Translation2d(xMin, yMin).rotateBy(heading)),
        center.plus(new Translation2d(xMin, yMax).rotateBy(heading))
      };
    }
  }

  /** Axis-aligned rectangle in field coordinates. */
  private record Rect(double xMin, double yMin, double xMax, double yMax) {}
}
