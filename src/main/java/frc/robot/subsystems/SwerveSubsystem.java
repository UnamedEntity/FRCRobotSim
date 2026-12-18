package frc.robot.subsystems;

import java.io.File;
import java.io.IOException;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.ToDoubleFunction;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;
import swervelib.SwerveDrive;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;

import static edu.wpi.first.units.Units.Meter;

public class SwerveSubsystem extends SubsystemBase {
    private final SwerveDrive swerveDrive;

    // Sim-only bump feel. Field-X slope (dz/dx) under a pose; 0 until SimManager provides one.
    private ToDoubleFunction<Pose2d> bumpSlopeSupplier = pose -> 0.0;
    // Tuning: start small so the tug is noticeable without losing control
    private static final double BUMP_GRAVITY_GAIN = 0.25;
    private static final double BUMP_SPEED_SCALE = 0.8;

    public SwerveSubsystem() {
        SwerveDriveTelemetry.verbosity = TelemetryVerbosity.HIGH;
        File swerveJsonDirectory = new File(Filesystem.getDeployDirectory(), "swerve");
        Pose2d startingPose = new Pose2d(new Translation2d(Meter.of(1), Meter.of(4)), Rotation2d.fromDegrees(0));
        try {
            swerveDrive = new SwerveParser(swerveJsonDirectory).createSwerveDrive(8.0, startingPose);
        } catch (IOException e) {
            throw new RuntimeException("Failed to load swerve drive configuration", e);
        }
    }

    public Pose2d getPose() {
        return swerveDrive.getPose();
    }

    public Optional<Pose2d> getSimPose() {
        return swerveDrive.getSimulationDriveTrainPose();
    }

    public Optional<swervelib.simulation.ironmaple.simulation.drivesims.SwerveDriveSimulation> getMapleSimDrive() {
        return swerveDrive.getMapleSimDrive();
    }

    /** Pass simManager::getBumpSlopeX so driving over a bump slows climbing and pulls downhill. */
    public void setBumpSlopeSupplier(ToDoubleFunction<Pose2d> supplier) {
        bumpSlopeSupplier = supplier;
    }

    public Command driveFieldOriented(
        DoubleSupplier xVelocity,
        DoubleSupplier yVelocity,
        DoubleSupplier omega) {
    return run(() -> {
        double vx = xVelocity.getAsDouble();
        double vy = yVelocity.getAsDouble();
        double omegaRad = omega.getAsDouble();

        if (Robot.isSimulation()) {
            Optional<Pose2d> simPose = swerveDrive.getSimulationDriveTrainPose();
            double slopeX = simPose.map(bumpSlopeSupplier::applyAsDouble).orElse(0.0);
            if (Math.abs(slopeX) > 1e-4) {
                // Downhill pull along field X (opposite sign of the uphill slope)
                double gravityBias = -9.81 * Math.sin(Math.atan(slopeX)) * BUMP_GRAVITY_GAIN;
                // drive(ChassisSpeeds) is robot-relative, so rotate the field-X bias into the robot frame
                Translation2d bias = new Translation2d(gravityBias, 0.0)
                    .rotateBy(simPose.get().getRotation().unaryMinus());
                vx = vx * BUMP_SPEED_SCALE + bias.getX();
                vy = vy * BUMP_SPEED_SCALE + bias.getY();
            }
        }

        swerveDrive.drive(new ChassisSpeeds(vx, vy, omegaRad));
    });
    }

    public void resetPose(Pose2d pose) {
    swerveDrive.resetOdometry(pose);
    swerveDrive.getMapleSimDrive()
        .ifPresent(sim -> sim.setSimulationWorldPose(pose));
    }   

}