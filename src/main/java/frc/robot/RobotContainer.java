// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.OperatorConstants;


import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.SwerveSubsystem;
import frc.robot.sim.SimManager;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {

  // The robot's subsystems and commands are defined here...
  public final SwerveSubsystem swerveSubsystem;
  public final IntakeSubsystem intakeSubsystem;
  public final ShooterSubsystem shooterSubsystem;
  public SimManager simManager;

  private final CommandXboxController driverController = new CommandXboxController(0);

private static final double DEADBAND = 0.08;
// Match the maximumSpeed you passed into createSwerveDrive(...)
private static final double MAX_SPEED = 8.0; // m/s
private static final double MAX_ANGULAR_SPEED = Math.PI * 2; // rad/s (1 full turn/sec)

  /** The container for the robot. Contains subsys*tems, OI devices, and commands. */
  public RobotContainer() {

    swerveSubsystem = new SwerveSubsystem();
    intakeSubsystem = new IntakeSubsystem(swerveSubsystem.getMapleSimDrive());
    shooterSubsystem = new ShooterSubsystem(swerveSubsystem.getMapleSimDrive(), intakeSubsystem);
    // YAGSL registers its drivetrain in its own (shaded) maple-sim arena, which already defaults
    // to Arena2026Rebuilt. Don't overrideInstance() here: it would replace the arena the robot lives in.
    if (Robot.isSimulation()) {
      simManager = new SimManager(swerveSubsystem);
      swerveSubsystem.setBumpSlopeSupplier(simManager::getBumpSlopeX);
    }

    // Configure the trigger bindings
    configureBindings();
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link
   * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for {@link
   * CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
   * PS4} controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
   * joysticks}.
   */
  private void configureBindings() {
    swerveSubsystem.setDefaultCommand(
    swerveSubsystem.driveFieldOriented(
        () -> -MathUtil.applyDeadband(driverController.getLeftY(), DEADBAND) * MAX_SPEED,
        () -> -MathUtil.applyDeadband(driverController.getLeftX(), DEADBAND) * MAX_SPEED,
        () -> -MathUtil.applyDeadband(driverController.getRightX(), DEADBAND) * MAX_ANGULAR_SPEED));
    // Press A to reset both odometry and the physics chassis back to spawn
    driverController.a().onTrue(
        Commands.runOnce(() -> swerveSubsystem.resetPose(new Pose2d(1, 4, Rotation2d.fromDegrees(0)))));
    // Hold right trigger to run the intake
    driverController.rightTrigger().whileTrue(intakeSubsystem.intakeCommand());
    // Hold left trigger to shoot (face the hub; speed is set from distance)
    driverController.leftTrigger().whileTrue(shooterSubsystem.shootCommand());
    
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return null;
  }
}
