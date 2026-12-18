package frc.robot.subsystems;

import java.io.File;
import java.io.IOException;
import java.util.Optional;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import swervelib.SwerveDrive;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;

import static edu.wpi.first.units.Units.Meter;

public class SwerveSubsystem extends SubsystemBase {
    private final SwerveDrive swerveDrive;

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
}