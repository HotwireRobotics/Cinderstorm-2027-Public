package frc.robot.simulation;

import static edu.wpi.first.units.Units.Inches;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/** Shared fuel simulation for the field. Only touched in simulation. */
public final class FuelField {
  // Fuel positions are the heaviest live data; publishing every loop bloats AdvantageScope's
  // live history until it lags.
  private static final int PUBLISH_PERIOD_LOOPS = 5; // 10 Hz

  private static Gamepiece fuel;
  private static int loops = 0;

  private FuelField() {}

  /** The fuel simulation, started on first use. */
  public static Gamepiece get() {
    if (fuel == null) {
      fuel = new Gamepiece();
      fuel.spawnStartingFuel();
      fuel.setSubticks(5);
      fuel.enableAirResistance();
      fuel.start();
    }
    return fuel;
  }

  /** Register the robot body so fuel collides with it and can be launched from it. */
  public static void registerRobot(Supplier<Pose2d> pose, Supplier<ChassisSpeeds> fieldSpeeds) {
    get().registerRobot(Inches.of(35), Inches.of(35), Inches.of(4), pose, fieldSpeeds);
  }

  /** Step the simulation. Call once per loop. */
  public static void update() {
    get().updateSim();

    if (loops++ % PUBLISH_PERIOD_LOOPS == 0) {
      Logger.recordOutput("Simulation/Fuel", get().getFuelPositions());
    }

    Logger.recordOutput("Simulation/Score/Blue", Gamepiece.Hub.BLUE_HUB.getScore());
    Logger.recordOutput("Simulation/Score/Red", Gamepiece.Hub.RED_HUB.getScore());
  }

  /** Respawn starting fuel and clear scores. */
  public static void reset() {
    get().clearFuel();
    get().spawnStartingFuel();

    Gamepiece.Hub.BLUE_HUB.resetScore();
    Gamepiece.Hub.RED_HUB.resetScore();
  }
}
