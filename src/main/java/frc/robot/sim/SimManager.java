package frc.robot.sim;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import frc.robot.subsystems.SwerveSubsystem;
import java.util.List;
import swervelib.simulation.ironmaple.simulation.SimulatedArena;



public class SimManager {
    public final SwerveSubsystem swerve;

    private final StructPublisher<Pose2d> odmetryPub = NetworkTableInstance.getDefault().getStructTopic("Sim/OdometryPose", Pose2d.struct).publish();
    private final StructPublisher<Pose2d> truthPub = NetworkTableInstance.getDefault().getStructTopic("Sim/GroundTruthPose", Pose2d.struct).publish();
    private final StructPublisher<Pose3d> truth3dPub = NetworkTableInstance.getDefault().getStructTopic("Sim/GroundTruthPose3d", Pose3d.struct).publish();
    private final IntegerPublisher blueScorePub = NetworkTableInstance.getDefault().getIntegerTopic("Sim/BlueScore").publish();
    private final IntegerPublisher redScorePub = NetworkTableInstance.getDefault().getIntegerTopic("Sim/RedScore").publish();
    private final StructArrayPublisher<Pose3d> gamePiecesPub = NetworkTableInstance.getDefault().getStructArrayTopic("Sim/GamePieces", Pose3d.struct).publish();

    private static final String GAME_PIECE_TYPE = "Fuel";


    public record BumpZone(double minX, double maxX, double minY, double maxY, double heightMeters) {
        public boolean contains(Pose2d pose) {
            double x = pose.getX();
            double y = pose.getY();
            return x >= minX && x <= maxX && y >= minY && y <= maxY;
        }

        double centerX() { return (minX + maxX) / 2.0; }
        double halfWidth() { return (maxX - minX) / 2.0; }

        double phase(Pose2d pose) {
            double d = MathUtil.clamp(pose.getX() - centerX(), -halfWidth(), halfWidth());
            return Math.PI * d / halfWidth();
        }

      
        double height(Pose2d pose) {
            return (heightMeters / 2.0) * (1.0 + Math.cos(phase(pose)));
        }

    
        double slopeX(Pose2d pose) {
            return -(heightMeters * Math.PI / (2.0 * halfWidth())) * Math.sin(phase(pose));
        }
    }

   
    private static final double BLUE_HUB_X = 4.5974;
    private static final double RED_HUB_X = 11.938;
    private static final double HUB_Y = 4.034536;
    private static final double BUMP_HALF_X = Inches.of(47).in(Meters) / 2.0;
    private static final double HUB_HALF_Y = Inches.of(47).in(Meters) / 2.0;
    private static final double RAMP_HALF_Y = Inches.of(217).in(Meters) / 2.0;
    // TODO: check against the official 2026 field drawings
    private static final double BUMP_HEIGHT = 0.16;

    private final List<BumpZone> bumps = List.of(
        bumpBeside(BLUE_HUB_X, false), bumpBeside(BLUE_HUB_X, true),
        bumpBeside(RED_HUB_X, false), bumpBeside(RED_HUB_X, true));

    private static BumpZone bumpBeside(double hubX, boolean above) {
        double minY = above ? HUB_Y + HUB_HALF_Y : HUB_Y - RAMP_HALF_Y;
        double maxY = above ? HUB_Y + RAMP_HALF_Y : HUB_Y - HUB_HALF_Y;
        return new BumpZone(hubX - BUMP_HALF_X, hubX + BUMP_HALF_X, minY, maxY, BUMP_HEIGHT);
    }

    public SimManager(SwerveSubsystem swerve) {
        this.swerve = swerve;

        System.out.println("Sim Active");
        SimulatedArena.getInstance().resetFieldForAuto();
    }

    
    public double getBumpSlopeX(Pose2d pose) {
        for (BumpZone bump : bumps) {
            if (bump.contains(pose)) return bump.slopeX(pose);
        }
        return 0.0;
    }

    private Pose3d computeBumpPose3d(Pose2d flatPose) {
        double yaw = flatPose.getRotation().getRadians();
        for (BumpZone bump : bumps) {
            if (bump.contains(flatPose)) {
                double slopeX = bump.slopeX(flatPose);

                double pitch = -Math.atan(slopeX * Math.cos(yaw));
                double roll = Math.atan(-slopeX * Math.sin(yaw));
                return new Pose3d(flatPose.getX(), flatPose.getY(), bump.height(flatPose), new Rotation3d(roll, pitch, yaw));
            }
        }
        return new Pose3d(flatPose.getX(), flatPose.getY(), 0.0, new Rotation3d(0.0, 0.0, yaw));
    }

    public void update() {

        // publish odometry pose
        odmetryPub.set(swerve.getPose());
        //publish actual pose 
        swerve.getSimPose().ifPresent(pose -> {
            truthPub.set(pose);
            truth3dPub.set(computeBumpPose3d(pose));
        });

        //publish pieces
        var pieces = SimulatedArena.getInstance().getGamePiecesArrayByType(GAME_PIECE_TYPE);
        gamePiecesPub.set(pieces);

        // hub scoring is handled by the arena; points only count while that alliance's hub is active
        blueScorePub.set(SimulatedArena.getInstance().getScore(true));
        redScorePub.set(SimulatedArena.getInstance().getScore(false));
    }
}
