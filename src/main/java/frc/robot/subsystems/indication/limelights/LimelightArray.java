package frc.robot.subsystems.indication.limelights;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Dashboard;
import frc.robot.constants.LimelightHelpers;
import frc.robot.constants.LimelightHelpers.PoseEstimate;
import java.util.function.BiConsumer;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class LimelightArray extends SubsystemBase {

  private static class Configuration {
    private static final Distance maxDistance = Meters.of(2.5);
    private static final Pipeline pipeline = Pipeline.MEGATAG2;

    // Standard deviation of a weight-1 measurement. Fusion weight scales with 1 / variance, so a
    // limelight's deviation is this divided by sqrt(weight).
    private static final double baseStdDev = 0.7 * Math.sqrt(2);

    public static class Limelight {
      private final String name;
      private final double weight;

      public Limelight(String name, double weight, Pose3d pose) {
        this.name = name;
        this.weight = weight;

        Rotation3d rot = pose.getRotation();
        LimelightHelpers.setCameraPose_RobotSpace(
            name,
            pose.getMeasureX().in(Meters),
            pose.getMeasureY().in(Meters),
            pose.getMeasureZ().in(Meters),
            rot.getMeasureX().in(Degrees),
            rot.getMeasureY().in(Degrees),
            rot.getMeasureZ().in(Degrees));
      }

      public String getName() {
        return name;
      }

      public Matrix<N3, N1> getStdDevs() {
        double xy = baseStdDev / Math.sqrt(weight);
        return VecBuilder.fill(xy, xy, Double.POSITIVE_INFINITY);
      }
    }

    private static final Limelight claire =
        new Limelight(
            "limelight-claire",
            1.0,
            new Pose3d(
              Meters.of(-0.2582333333333333),
              Meters.of(-0.26034999999999997),
              Meters.of(0.24764999999999998),
                new Rotation3d(Degrees.of(0), Degrees.of(30), Degrees.of(150))));

    private static final Limelight christ =
        new Limelight(
            "limelight-christ",
            1.0,
            new Pose3d(
                Meters.of(-0.2582333333333333), // forward
                Meters.of(0.26034999999999997), // side
                Meters.of(0.24764999999999998), // up
                new Rotation3d(Degrees.of(0), Degrees.of(30), Degrees.of(-150))));

    private static final Limelight court =
        new Limelight(
            "limelight-court",
            1.0,
            new Pose3d(
                Inches.of(-9.5),
                Inches.of(-10.5),
                Inches.of(20.5),
                new Rotation3d(Degrees.of(0), Degrees.of(37), Degrees.of(0))));

    static final Limelight[] limelights = {claire, christ, court};
  }

  /** Define assist mode for the internal IMU. */
  public static enum IMUMode {
    OFF(0),
    SEED(1),
    INTERNAL(2),
    MT1ASSIST(3),
    EXTERNAL(4);

    public final int mode;

    IMUMode(int mode) {
      this.mode = mode;
    }
  }

  /** IMU Mode. */
  private int mode = 0;

  /** Measurement pipeline choice. */
  public enum Pipeline {
    MEGATAG2,
    MEGATAG1
  }

  private Pose2d lastPoseEstimate;

  // Suppliers for rotation and pose.
  private final Supplier<Pose2d> pose;
  private final Supplier<Rotation2d> gyro;

  // Consumer for pose estimates and their standard deviations.
  private final BiConsumer<PoseEstimate, Matrix<N3, N1>> supply;

  public LimelightArray(
      Supplier<Pose2d> getPose,
      Supplier<Rotation2d> getGyro,
      BiConsumer<PoseEstimate, Matrix<N3, N1>> supplyMeasurement) {
    this.pose = getPose;
    this.gyro = getGyro;
    this.supply = supplyMeasurement;

    for (Configuration.Limelight limelight : Configuration.limelights) {
      LimelightHelpers.setPipelineIndex(limelight.getName(), 0);
      LimelightHelpers.SetIMUAssistAlpha(limelight.getName(), 0.005);
    }
  }

  /**
   * Set the alpha value for IMU assist on all limelights. Higher values will cause the internal IMU
   * to converge onto the assist source more rapidly.
   *
   * @param alpha
   */
  public void setIMUAssistAlpha(double alpha) {
    for (Configuration.Limelight limelight : Configuration.limelights) {
      LimelightHelpers.SetIMUAssistAlpha(limelight.getName(), alpha);
    }
  }

  /**
   * Set the IMU assist source for all limelights.
   *
   * @param mode
   */
  public void setIMUMode(IMUMode mode) {
    this.mode = mode.mode;
  }

  @Override
  public void periodic() {
    processMeasurements();
  }

  /**
   * Process measurements from all limelights. Every valid measurement is supplied to the consumer
   * with that limelight's standard deviations.
   */
  private void processMeasurements() {
    double heading = this.gyro.get().getMeasure().in(Degrees);
    Logger.recordOutput("Limelight/Heading", heading);

    for (Configuration.Limelight limelight : Configuration.limelights) {
      String name = limelight.getName();
      LimelightHelpers.SetIMUMode(name, mode);
      LimelightHelpers.SetRobotOrientation(name, heading, 0, 0, 0, 0, 0);

      PoseEstimate estimate = getEstimation(name);
      boolean valid = isValidEstimate(estimate);
      Logger.recordOutput(name + " Detecting", valid);

      String key = "Limelights/" + name.replaceFirst("^limelight-", "");
      Logger.recordOutput(key + "/IMU", mode);
      Logger.recordOutput(key + "/Pose", valid ? new Pose2d[] {estimate.pose} : new Pose2d[] {});
      Logger.recordOutput(key + "/dist", valid ? estimate.avgTagDist : Double.NaN);
      if (!valid) continue;

      lastPoseEstimate = estimate.pose;

      if (Dashboard.visionEnabled.get()) this.supply.accept(estimate, limelight.getStdDevs());
    }
  }

  /**
   * Determine whether a given pose estimate is valid based on the number of detected tags and the
   * average tag distance.
   *
   * @param estimation
   * @return
   */
  public boolean isValidEstimate(PoseEstimate estimation) {
    if (estimation == null) return false;
    return ((estimation.tagCount > 0)
        && (estimation.avgTagDist <= Configuration.maxDistance.in(Meters)));
  }

  /**
   * Get the last valid pose estimate from the limelight. Returns null if no valid estimates have
   * been recorded.
   *
   * @return
   */
  public Pose2d getLastPoseEstimate() {
    return lastPoseEstimate;
  }

  /**
   * Get the pose estimate from the limelight based on the current pipeline. Returns null if no
   * valid targets are detected.
   *
   * @param limelight
   * @return
   */
  private PoseEstimate getEstimation(String limelight) {
    return Configuration.pipeline.equals(Pipeline.MEGATAG2)
        ? LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(limelight)
        : LimelightHelpers.getBotPoseEstimate_wpiBlue(limelight);
  }
}
