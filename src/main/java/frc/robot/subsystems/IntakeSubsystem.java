package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.Optional;
// YAGSL's shaded maple-sim: the intake must attach to the drivetrain sim in YAGSL's arena
import swervelib.simulation.ironmaple.simulation.IntakeSimulation;
import swervelib.simulation.ironmaple.simulation.drivesims.SwerveDriveSimulation;

/**
 * Ground intake for fuel. In simulation it's backed by maple-sim's IntakeSimulation, which collects
 * any fuel the extended intake touches. On the real robot it's a no-op until motors are added.
 */
public class IntakeSubsystem extends SubsystemBase {
    // must match GamePieceInfo.type (RebuiltFuelOnField.REBUILT_FUEL_INFO)
    private static final String GAME_PIECE_TYPE = "Fuel";
    // Tune to the real mechanism
    private static final double INTAKE_WIDTH_METERS = 0.60;
    private static final double INTAKE_EXTENSION_METERS = 0.20;
    private static final int CAPACITY = 30;

    private final Optional<IntakeSimulation> intakeSim;

    private final IntegerPublisher fuelCountPub =
        NetworkTableInstance.getDefault().getIntegerTopic("Intake/FuelCount").publish();
    private final BooleanPublisher runningPub =
        NetworkTableInstance.getDefault().getBooleanTopic("Intake/Running").publish();

    /** @param driveSim YAGSL's maple-sim drivetrain (SwerveSubsystem.getMapleSimDrive()); empty on a real robot */
    public IntakeSubsystem(Optional<SwerveDriveSimulation> driveSim) {
        // Over-the-bumper intake on the front: only extends (and collides) while running
        intakeSim = driveSim.map(drive -> IntakeSimulation.OverTheBumperIntake(
            GAME_PIECE_TYPE,
            drive,
            Meters.of(INTAKE_WIDTH_METERS),
            Meters.of(INTAKE_EXTENSION_METERS),
            IntakeSimulation.IntakeSide.FRONT,
            CAPACITY));
    }

    public void start() {
        intakeSim.ifPresent(IntakeSimulation::startIntake);
      
    }

    public void stop() {
        intakeSim.ifPresent(IntakeSimulation::stopIntake);
       
    }

    public int getFuelCount() {
        return intakeSim.map(IntakeSimulation::getGamePiecesAmount).orElse(0);
    }

    public boolean isFull() {
        return getFuelCount() >= CAPACITY;
    }

    /** Removes one held fuel (to feed the shooter). Returns false if the intake is empty. */
    public boolean takeFuel() {
        return intakeSim.map(IntakeSimulation::obtainGamePieceFromIntake).orElse(false);
    }

    public Command intakeCommand() {
        return startEnd(this::start, this::stop).withName("Intake");
    }

    @Override
    public void periodic() {
        fuelCountPub.set(getFuelCount());
        runningPub.set(intakeSim.map(IntakeSimulation::isRunning).orElse(false));
    }
}
