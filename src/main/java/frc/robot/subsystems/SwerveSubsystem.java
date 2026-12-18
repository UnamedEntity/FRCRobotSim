package frc.robot.subsystems;

import java.io.File;
import java.io.IOException;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import swervelib.SwerveDrive;
import swervelib.parser.SwerveParser;
import static edu.wpi.first.units.Units.Meter;

public class SwerveSubsystem extends SubsystemBase {
    public SwerveSubsystem() throws IOException {
        File swerveJsonDirectory = new File(Filesystem.getDeployDirectory(), "swerve");
        Pose2d startingPose = new Pose2d(
            new Translation2d(Meter.of(1), Meter.of(4)),
            Rotation2d.fromDegrees(0));
        SwerveDrive swerveDrive = new SwerveParser(swerveJsonDirectory).createSwerveDrive(8.0, startingPose);
    }


}