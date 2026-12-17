package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.Orientation;
import frc.robot.constants.Constants;
import frc.robot.subsystems.drive.Drivetrain;
import frc.robot.subsystems.hopper.Hopper;
import frc.robot.subsystems.hopper.HopperIO;
import frc.robot.subsystems.hopper.HopperIOSim;
import frc.robot.subsystems.hopper.HopperIOTalonFX;
import frc.robot.subsystems.indication.LuminalArray;
import frc.robot.subsystems.indication.Viewport;
import frc.robot.subsystems.indication.limelights.LimelightArray;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIO;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.intake.IntakeIOTalonFX;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterIO;
import frc.robot.subsystems.shooter.ShooterIOSim;
import frc.robot.subsystems.shooter.ShooterIOTalonFX;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

public class RobotContainer {
    // Subsystems.

    public final Drivetrain drive;
    public final Intake intake;
    public final Shooter shooter;
    public final Hopper hopper;
    public final LuminalArray lights;
    public final LimelightArray vision;
    public final Viewport camera;

    // Static configuration.
    private final boolean firstPerson = false;

    // Suppliers.
    public final BooleanSupplier aligned;
    public final Supplier<AngularVelocity> velocity;

    public enum VelocityType {
        STATIC,
        REGRESSION,
        TESTING,
        AUTO
    }

    // Mutable state.
    public boolean inverse = false;
    public double testVelocity = 0;
    public final Supplier<Integer> kInverse = () -> (inverse ? -1 : 1);
    public VelocityType velocityType = VelocityType.STATIC;

    private final LoggedDashboardChooser<Command> autoChooser;

    public RobotContainer() {
        drive = new Drivetrain(Constants.currentMode);

        aligned
                = ()
                -> drive
                        .getRotation()
                        .getMeasure()
                        .isNear(drive.getRotationTarget().getMeasure(), Constants.Shooter.kAlignmentError);

        velocity
                = ()
                -> switch (velocityType) {
            case STATIC ->
                Constants.Shooter.kSpeed;
            case REGRESSION, AUTO ->
                Constants.regress(aimDistance());
            case TESTING ->
                RPM.of(SmartDashboard.getNumber("Test Shooter RPM", testVelocity));
        };

        final HopperIO hopperIO;
        final IntakeIO intakeIO;
        final ShooterIO shooterIO;
        switch (Constants.currentMode) {
            case REAL -> {
                hopperIO = new HopperIOTalonFX();
                intakeIO = new IntakeIOTalonFX();
                shooterIO = new ShooterIOTalonFX();
            }
            case SIM -> {
                // Simulated mechanisms pass fuel through the simulated hopper.
                HopperIOSim hopperSim = new HopperIOSim();
                hopperIO = hopperSim;
                intakeIO = new IntakeIOSim(hopperSim, drive.getChassisSim());
                shooterIO = new ShooterIOSim(hopperSim);
            }
            default -> {
                hopperIO = new HopperIO() {
                };
                intakeIO = new IntakeIO() {
                };
                shooterIO = new ShooterIO() {
                };
            }
        }

        shooter = new Shooter(shooterIO, () -> velocity.get().times(kInverse.get()));
        intake = new Intake(intakeIO, () -> Constants.Intake.kSpeed * kInverse.get());
        hopper = new Hopper(hopperIO, () -> Constants.Hopper.kSpeed * kInverse.get());

        lights = new LuminalArray();
        vision = new LimelightArray(drive::getPose, drive::getRotation, drive::addVisionMeasurement);
        camera = new Viewport(0);

        configureButtonBindings();

        // Wrist commands.
        final Command raiseWrist = intake.raiseWrist(Degrees.of(60));
        final Command lowerWrist = intake.lowerWrist().andThen(Commands.waitTime(Seconds.of(0.5)));
        final Command thirdMagnitude
                = intake.oscillateArm(Rotations.of(0.17), Constants.Intake.kOscillationFrequency);
        final Command secondMagnitude
                = intake.oscillateArm(Rotations.of(0.12), Constants.Intake.kOscillationFrequency);
        final Command firstMagnitude
                = intake.oscillateArm(Rotations.of(0.0), Constants.Intake.kOscillationFrequency);

        // Drivetrain commands.
        final Command stopDrive = Commands.runOnce(() -> drive.stop());
        final Command lockDrive = Commands.runOnce(() -> drive.stopWithX());

        // Firing sequence.
        final Command initializeFiring
                = Commands.sequence(lockDrive, velocity(VelocityType.AUTO), shooter.run(), intake.run());

        final Command initializeFeeding
                = Commands.sequence(Commands.waitTime(Constants.Shooter.kChargeUpTime), hopper.run());

        final Command oscillateIntakeSequence
                = firstMagnitude
                        .raceWith(Commands.waitTime(Constants.Shooter.kUntilSecondMagnitude))
                        .andThen(
                                secondMagnitude.raceWith(Commands.waitTime(Constants.Shooter.kUntilThirdMagnitude)))
                        .andThen(thirdMagnitude);

        final Command terminateFiring
                = Commands.parallel(shooter.halt(), hopper.halt(), lowerWrist, velocity(VelocityType.STATIC));

        final Command runFiringSequence
                = Commands.sequence(
                        initializeFiring,
                        initializeFeeding,
                        Commands.waitTime(Constants.Shooter.kFiringTime).raceWith(oscillateIntakeSequence),
                        terminateFiring);

        // PathPlanner named commands.
        NamedCommands.registerCommand("Firing Sequence", runFiringSequence);
        NamedCommands.registerCommand("Start Intaking", intake.run());
        NamedCommands.registerCommand("Stop Intaking", intake.halt());
        NamedCommands.registerCommand(
                "Intake Period", intake.run().repeatedly().finallyDo(() -> intake.halt()));
        NamedCommands.registerCommand("Raise Intake", raiseWrist);
        NamedCommands.registerCommand("Lower Intake", lowerWrist);
        NamedCommands.registerCommand("Stop", stopDrive);

        // Autonomous selector.
        autoChooser = new LoggedDashboardChooser<>("Auto Choices", new SendableChooser<Command>());

        if (Constants.deployment == Constants.Deployment.TESTING) {
            // Drivetrain characterization.
            autoChooser.addOption(
                    "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
            autoChooser.addOption(
                    "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
            autoChooser.addOption(
                    "Drive SysId (Quasistatic Forward)",
                    drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
            autoChooser.addOption(
                    "Drive SysId (Quasistatic Reverse)",
                    drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
            autoChooser.addOption(
                    "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
            autoChooser.addOption(
                    "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));

            // Shooter characterization.
            autoChooser.addOption("Right Shooter SysId", shooter.sysIdRightAnalysis());
            autoChooser.addOption("Left Shooter SysId", shooter.sysIdLeftAnalysis());
            autoChooser.addOption("Feeder SysId", shooter.sysIdFeederAnalysis());

            autoChooser.addOption("Shooting Sequence", runFiringSequence);
        }

        autoChooser.addOption("Back-Up (Centre)", new PathPlannerAuto("AC-Back-Up"));
        autoChooser.addOption("Bump (Right)", new PathPlannerAuto("AC-Bump-Neutral-Shoot", false));
        autoChooser.addOption("Bump (Left)", new PathPlannerAuto("AC-Bump-Neutral-Shoot", true));
        autoChooser.addOption("Bineutral (Right)", new PathPlannerAuto("AC-Bineutral-Trench", false));
        autoChooser.addOption("Bineutral (Left)", new PathPlannerAuto("AC-Bineutral-Trench", true));
        autoChooser.addOption("Back-Up (Depot)", new PathPlannerAuto("AC-Back-Up-Depot", false));
    }

    private Command velocity(VelocityType type) {
        return Commands.runOnce(() -> velocityType = type);
    }

    private Command invertion(boolean value) {
        return Commands.runOnce(() -> inverse = value);
    }

    /**
     * Distance from the robot to where it is aiming: the hub, or a passing
     * corner.
     */
    private Distance aimDistance() {
        Pose2d robot = drive.getPose();
        return Meters.of(Orientation.aimPoint(robot).getDistance(robot.getTranslation()));
    }

    /**
     * The active orientation goal. The driver's d-pad takes priority over
     * aiming at the hub.
     */
    private Optional<Orientation> orientationGoal() {
        Optional<Orientation> driver
                = Orientation.fromPOV(Constants.Joysticks.driver.getHID().getPOV());
        if (driver.isPresent()) {
            return driver;
        }
        if (aimButton().getAsBoolean()) {
            return Optional.of(Orientation.HUB);
        }
        return Optional.empty();
    }

    /**
     * B on either controller aims at the hub with regression velocity.
     */
    private Trigger aimButton() {
        return Constants.Joysticks.driver.b().or(Constants.Joysticks.operator.b()).or(Constants.Joysticks.operator.x());
    }

    /**
     * Run the intake rollers while held.
     */
    private void bindIntake(Trigger trigger) {
        trigger.onTrue(intake.run().repeatedly()).onFalse(intake.halt());
    }

    /**
     * Shoot while held, feeding the hopper once the shooter is up to speed.
     */
    private void bindShooter(Trigger trigger) {
        trigger
                .whileTrue(
                        shooter
                                .run()
                                .repeatedly()
                                .alongWith(
                                        Commands.either(hopper.run(), hopper.halt(), () -> shooter.isReady())
                                                .repeatedly()))
                .onFalse(shooter.halt().alongWith(hopper.halt()));
    }

    /**
     * Heading for the active orientation goal, published as the drive's
     * rotation target.
     */
    private Rotation2d orientationTarget() {
        Optional<Orientation> goal = orientationGoal();
        if (goal.isEmpty()) {
            return drive.getRotation();
        }

        Rotation2d target = goal.get().target(drive.getPose());
        drive.setRotationTarget(target);
        Logger.recordOutput("Drive/Orientation/Goal", goal.get().name());
        Logger.recordOutput(
                "Drive/Orientation/Target", new Pose2d(drive.getPose().getTranslation(), target));
        return target;
    }

    /**
     * Orient the robot to face a supplied angle while driving.
     */
    private Command pointToAngle(Supplier<Rotation2d> rotation) {
        return DriveCommands.joystickDriveAtAngle(
                drive,
                () -> -Constants.Joysticks.driver.getLeftY(),
                () -> -Constants.Joysticks.driver.getLeftX(),
                rotation);
    }

    private void configureButtonBindings() {
        if (firstPerson) {
            drive.setDefaultCommand(
                    DriveCommands.firstPersonDrive(
                            drive,
                            () -> -Constants.Joysticks.operator.getLeftY(),
                            () -> -Constants.Joysticks.operator.getLeftX(),
                            () -> -Constants.Joysticks.operator.getRightX()));
        } else {
            drive.setDefaultCommand(
                    DriveCommands.joystickDrive(
                            drive,
                            () -> -Constants.Joysticks.driver.getLeftY(),
                            () -> -Constants.Joysticks.driver.getLeftX(),
                            () -> -Constants.Joysticks.driver.getRightX()));
        }

        // Driver: lock wheels.
        Constants.Joysticks.driver.rightBumper().onTrue(Commands.runOnce(drive::stopWithX, drive));

        // Driver: zero heading.
        Constants.Joysticks.driver
                .a()
                .onTrue(
                        Commands.runOnce(
                                ()
                                -> drive.setPose(
                                        new Pose2d(drive.getPose().getTranslation(), Rotation2d.kZero)),
                                drive)
                                .ignoringDisable(true));

        // Driver: counter-defense X-drive.
        Constants.Joysticks.driver.x().whileTrue(drive.stopX());

        // Driver d-pad faces a direction; B faces the hub. The d-pad wins when both are held.
        new Trigger(() -> orientationGoal().isPresent())
                .whileTrue(pointToAngle(this::orientationTarget));

        // Either B: regression velocity control, alongside hub orientation.
        aimButton()
                .whileTrue(velocity(VelocityType.REGRESSION))
                .whileFalse(velocity(VelocityType.STATIC));

        // Driver (testing only): intake and shooter on the triggers, mirroring the operator.
        if (Constants.deployment == Constants.Deployment.TESTING) {
            bindIntake(Constants.Joysticks.driver.leftTrigger());
            bindShooter(Constants.Joysticks.driver.rightTrigger());
        }

        // Operator: raise intake and run rollers to agitate fuel.
        Constants.Joysticks.operator
                .povUp()
                .onTrue(intake.raiseWrist(Degrees.of(60)).alongWith(intake.run().repeatedly()))
                .whileFalse(intake.lowerWrist().alongWith(intake.halt()));

        // Operator: run intake rollers.
        bindIntake(Constants.Joysticks.operator.leftTrigger());

        // Operator: shoot.
        bindShooter(Constants.Joysticks.operator.rightTrigger());

        // Operator: spin up shooter.
        Constants.Joysticks.operator
                .rightBumper()
                .whileTrue(shooter.run().repeatedly())
                .onFalse(shooter.halt());

        // Operator: run hopper.
        Constants.Joysticks.operator
                .leftBumper()
                .whileTrue(hopper.run().repeatedly())
                .whileFalse(hopper.halt());

        // Operator: invert all mechanisms.
        Constants.Joysticks.operator.povLeft().whileTrue(invertion(true)).whileFalse(invertion(false));
    }

    /**
     * Stops every mechanism and clears latched operator state. Mechanism
     * commands only set an output once, so cancelling them leaves motors
     * running.
     */
    public void stopMechanisms() {
        shooter.stall();
        hopper.stop();
        intake.stopRollers();
        drive.stop();
        velocityType = VelocityType.STATIC;
        inverse = false;
    }

    /**
     * Supplies the autonomous command selected on the dashboard.
     */
    public Command getAutonomousCommand() {
        return autoChooser.get();
    }

    /**
     * Seeds the robot pose with the starting pose of the selected PathPlanner
     * auto, if any.
     */
    public void seedAutonomousPose(Command autonomousCommand) {
        if (!(autonomousCommand instanceof PathPlannerAuto selectedAuto)) {
            return;
        }

        Pose2d startingPose = selectedAuto.getStartingPose();
        if (startingPose == null) {
            return;
        }

        drive.setPose(startingPose);
        Logger.recordOutput("AutoSeedPose", startingPose);
    }
}
