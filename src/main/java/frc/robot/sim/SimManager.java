package frc.robot.sim;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import frc.robot.subsystems.SwerveSubsystem;
import org.ironmaple.simulation.SimulatedArena;



public class SimManager {
    public final SwerveSubsystem swerve;

    private final StructPublisher<Pose2d> odmetryPub = NetworkTableInstance.getDefault().getStructTopic("Sim/OdometryPose", Pose2d.struct).publish();
    private final StructPublisher<Pose2d> truthPub = NetworkTableInstance.getDefault().getStructTopic("Sim/GroundTruthPose", Pose2d.struct).publish();

    public SimManager(SwerveSubsystem swerve) {
        this.swerve = swerve;
        
        // check if we are in simulation
        System.out.println("Sim Active");
    }

    public void update() {
        // ridigd body physics simulation
        SimulatedArena.getInstance().simulationPeriodic();

        // publish odometry pose
        odmetryPub.set(swerve.getPose());
        //publish actual pose if available
        swerve.getSimPose().ifPresent(pose -> truthPub.set(pose));

        //publish pieces 
        var pieces = SimulatedArena.getInstance().getGamePiecesArrayByType("Fuel");
    }
}
