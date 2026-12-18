# Robot Sim 2026 Rebuilt

## Current State
- Good: Swerve Simulation 
- Bad: Intake, Shooter Simulation

## What you need
- WPILib 2026
- Advantage Scope 2026
- Xbox Controller (for shooting and intake)
  
## Dependencies
-YAGSL
-maple-sim
-Phoenix 6
-REVLib
-AdvantageKit

## Step-by-Step Walkthrough

### Install WPIlib 2026
-https://github.com/wpilibsuite/allwpilib/releases

### Open Project
- Open WPIlib in VS Code
- Click the WPILib Icon(top right)
- Type in the search bar "Import Project" and select the Import Project option
- Select the desired project folder
- Type in Team Number
- Complete the import

### Install Dependencies
- Go to the WPILib Vendor Depdencies Icon(icon is in the middle on the far left)
- Install the dependencies listed above

### Start Simulation
- Click on the WPILib Icon
- Select Simulate Robot Code
- Select Simulation GUI
- Drag the Xbox controller icon on the far left to joystick 0
- Click the teleop button on the top left

### Open AdvantageScope 
- Click File
- Click Connect to Simulator
- Click Defualt(Netowrk Table 4)
- Go to the SearchBar on the left
- Search for GroundTruthPose3d, and GamePieces
- Drag them to the box in the bottom center
- Click on the eye to make them visible

## Controls

### Xbox controller (Joystick 0)

| Input | Action |
|-------|--------|
| Left stick | Drive (forward/back, strafe left/right) |
| Right stick X | Rotate |
| **Right trigger** (hold) | Run intake: drive over Fuel to pick it up (holds up to 30) |
| **Left trigger** (hold) | Shoot: robot faces the hub and sets launch speed from distance |
| **A** | Reset the robot to its starting position (x = 1 m, y = 4 m, facing 0°) |

Top speed is 8 m/s and 1 turn per second; stick input below 8% is ignored (deadband).

### Keyboard controls
The keyboard mapping is set in `simgui-ds.json`. With **Keyboard 0** on Joystick[0]:

| Key | Action |
|-----|--------|
| `W` / `S` | Drive forward / back |
| `A` / `D` | Strafe left / right |
| `R` (hold until the value builds up) | Left trigger (Shoot) |
| `Z` | A button (Reset position) |

The keyboard has no right stick or right trigger, so you **can't rotate or intake** with it. Use an Xbox controller for the full experience.

---

## Telemetry

All values are published to NetworkTables. View them in AdvantageScope, Glass or Elastic.

| Topic | Meaning |
|-------|---------|
| `Sim/GroundTruthPose`, `Sim/GroundTruthPose3d` | Real robot pose from the physics engine |
| `Sim/OdometryPose` | Pose estimated by the swerve odometry |
| `Sim/GamePieces` | Positions of all Fuel |
| `Sim/BlueScore`, `Sim/RedScore` | Current hub scores |
| `Intake/FuelCount`, `Intake/Running` | Fuel held and whether the intake is on |
| `Shooter/DistanceToHub`, `Shooter/InRange` | Distance to your hub and whether a shot can reach it |
| `Shooter/LaunchSpeed`, `Shooter/RecommendedRPM` | Calculated shot values |
| `Shooter/TargetRPM` | **Editable** flywheel RPM (0 to 6000, default 4000). Change it live to tune shots |

---

## Troubleshooting

| Problem | Fix |
|---------|-----|
| `BUILD FAILED` on first build | Check your internet connection (vendor libraries must download once), then build again. Make sure you're in **WPILib VS Code 2026**, which uses JDK 17. |
| Sim window opens, but robot won't move | Click **Teleoperated** in Robot State, and make sure your controller is on **Joystick[0]**, not just listed under System Joysticks. |
| Controller shows up, but sticks do nothing | Make sure it's in gamepad (XInput) mode; on some controllers, hold the mode button. |
| AdvantageScope shows no data | Use **File → Connect to Simulator**, not "Connect to Robot". The sim must already be running. |
| Robot is in the wrong place or stuck | Press **A** to reset its position. |
| Want to start fresh | Close the Sim GUI window (or press `Ctrl+C` in the terminal) and run **Simulate Robot Code** again. |
