package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoubleEntry;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.Optional;
import swervelib.simulation.ironmaple.simulation.SimulatedArena;
import swervelib.simulation.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import swervelib.simulation.ironmaple.simulation.gamepieces.GamePieceProjectile;
import swervelib.simulation.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnFly;


public class ShooterSubsystem extends SubsystemBase {
    // Hub centre (from maple-sim's RebuiltHub). The hub counts fuel that falls within ~0.6 m of this point.
    private static final Translation3d BLUE_HUB = new Translation3d(4.5974, 4.034536, 1.5748);
    private static final Translation3d RED_HUB = new Translation3d(11.938, 4.034536, 1.5748);

    // Tune to the real mechanism
    private static final Translation2d SHOOTER_OFFSET = new Translation2d(-0.15, 0.0); // robot frame, m
    private static final double SHOOTER_HEIGHT_METERS = 0.50;
    private static final double SHOOTER_ANGLE_RAD = Math.toRadians(60);
    // Flywheel
    public static final double DEFAULT_RPM = 4000.0;
    private static final double MAX_RPM = 6000.0; // roughly a Kraken/Falcon free speed at 1:1
    private static final double WHEEL_DIAMETER_METERS = 0.1016; // 4 in

    private static final double EXIT_SPEED_RATIO = 0.42;
    // How far above/below the hub centre a ball can pass and still count (hub catch radius is ~0.6 m)
    private static final double HUB_HEIGHT_TOLERANCE_METERS = 0.5;
    private static final double SHOTS_PER_SECOND = 6.0;
    // maple-sim uses g = 11 m/s^2 for projectiles (GamePieceProjectile.GRAVITY), so aim with the same value
    private static final double GRAVITY = GamePieceProjectile.GRAVITY;

    private final Optional<SwerveDriveSimulation> driveSim;
    private final IntakeSubsystem intake;
    private final Timer shotTimer = new Timer();

    private final DoublePublisher distancePub =
        NetworkTableInstance.getDefault().getDoubleTopic("Shooter/DistanceToHub").publish();
    private final BooleanPublisher inRangePub =
        NetworkTableInstance.getDefault().getBooleanTopic("Shooter/InRange").publish();
    private final DoublePublisher speedPub =
        NetworkTableInstance.getDefault().getDoubleTopic("Shooter/LaunchSpeed").publish();
    private final DoublePublisher recommendedRpmPub =
        NetworkTableInstance.getDefault().getDoubleTopic("Shooter/RecommendedRPM").publish();
    // Editable at runtime from AdvantageScope / Glass / Elastic
    private final DoubleEntry targetRpmEntry =
        NetworkTableInstance.getDefault().getDoubleTopic("Shooter/TargetRPM").getEntry(DEFAULT_RPM);

    public ShooterSubsystem(Optional<SwerveDriveSimulation> driveSim, IntakeSubsystem intake) {
        this.driveSim = driveSim;
        this.intake = intake;
        targetRpmEntry.set(DEFAULT_RPM);
        shotTimer.start();
    }

    public double getTargetRPM() {
        return MathUtil.clamp(targetRpmEntry.get(), 0.0, MAX_RPM);
    }

    public void setTargetRPM(double rpm) {
        targetRpmEntry.set(MathUtil.clamp(rpm, 0.0, MAX_RPM));
    }

    public Command setRPMCommand(double rpm) {
        return runOnce(() -> setTargetRPM(rpm)).withName("Set Shooter RPM " + rpm);
    }

    static double rpmToExitSpeed(double rpm) {
        return rpm / 60.0 * Math.PI * WHEEL_DIAMETER_METERS * EXIT_SPEED_RATIO;
    }

    static double exitSpeedToRpm(double speed) {
        return speed / (Math.PI * WHEEL_DIAMETER_METERS * EXIT_SPEED_RATIO) * 60.0;
    }

    private static Translation3d targetHub() {
        return DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red ? RED_HUB : BLUE_HUB;
    }

    private static Translation2d shooterPosition(Pose2d robotPose) {
        return robotPose.getTranslation().plus(SHOOTER_OFFSET.rotateBy(robotPose.getRotation()));
    }

    static Optional<Double> requiredExitSpeed(double distance, double heightDelta) {
        double rise = distance * Math.tan(SHOOTER_ANGLE_RAD);
        if (rise <= 2.0 * heightDelta) return Optional.empty(); 
        return Optional.of(distance / Math.cos(SHOOTER_ANGLE_RAD) * Math.sqrt(GRAVITY / (2.0 * (rise - heightDelta))));
    }

    /** True if a shot at this exit speed passes through the hub while falling. */
    static boolean wouldScore(double speed, double distance, double heightDelta) {
        if (speed <= 0) return false;
        double vx = speed * Math.cos(SHOOTER_ANGLE_RAD);
        double vz = speed * Math.sin(SHOOTER_ANGLE_RAD);
        double t = distance / vx; // time to reach the hub horizontally
        double heightAtHub = vz * t - 0.5 * GRAVITY * t * t; // relative to the shooter
        boolean falling = vz - GRAVITY * t < 0;
        return falling && Math.abs(heightAtHub - heightDelta) < HUB_HEIGHT_TOLERANCE_METERS;
    }

    /** Fires one fuel if the intake has one and the fire-rate limit allows. */
    public void shootOnce() {
        if (driveSim.isEmpty()) {
            return;
        }
        if (!shotTimer.hasElapsed(1.0 / SHOTS_PER_SECOND)) return;
        if (!intake.takeFuel()) return; // nothing loaded

        SwerveDriveSimulation drive = driveSim.get();
        Pose2d pose = drive.getSimulatedDriveTrainPose();
        double speed = rpmToExitSpeed(getTargetRPM());

        SimulatedArena.getInstance().addGamePieceProjectile(new RebuiltFuelOnFly(
            pose.getTranslation(),
            SHOOTER_OFFSET,
            drive.getDriveTrainSimulatedChassisSpeedsFieldRelative(),
            pose.getRotation(), 
            Meters.of(SHOOTER_HEIGHT_METERS),
            MetersPerSecond.of(speed),
            Radians.of(SHOOTER_ANGLE_RAD)));
        shotTimer.reset();
    }

    /** Shoots repeatedly while scheduled (e.g. while a button is held). */
    public Command shootCommand() {
        return run(this::shootOnce).withName("Shoot");
    }

    @Override
    public void periodic() {
        driveSim.ifPresent(drive -> {
            Pose2d pose = drive.getSimulatedDriveTrainPose();
            double distance = shooterPosition(pose).getDistance(targetHub().toTranslation2d());
            double heightDelta = targetHub().getZ() - SHOOTER_HEIGHT_METERS;
            double speed = rpmToExitSpeed(getTargetRPM());
            distancePub.set(distance);
            speedPub.set(speed);
            inRangePub.set(wouldScore(speed, distance, heightDelta));
            // 0 = no RPM can score from here (too close, or beyond MAX_RPM)
            double recommended = requiredExitSpeed(distance, heightDelta).map(ShooterSubsystem::exitSpeedToRpm).orElse(0.0);
            recommendedRpmPub.set(recommended <= MAX_RPM ? recommended : 0.0);
        });
    }
}
