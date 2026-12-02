# Atlas-II
Source code for the robot used in REBUILT developed by team 3329, the Wildbots!

## Prerequisites
- **WPILib 2026** - [Installation Guide](https://docs.wpilib.org/en/stable/docs/zero-to-robot/step-2/wpilib-setup.html)
    - Includes all needed dependencies

## Building and Deploying
### Build the Project
```sh
./gradlew build
```

### Deploy to Robot
```sh
./gradlew deploy
```

> [!IMPORTANT]
> The real swerve values in `SwerveConstants.java` and the path gains in `AutoConstants.java` are all `0` (marked `// TODO`).
> The robot code won't start until the swerve values are filled in. Most come from Tuner X's Swerve Project Generator.

## Simulation
The simulator uses the stand-in values in `SwerveConstants.Sim`, `AutoConstants.Sim`, and `PVConstants.Sim`. They aren't measured from our robot.

### Run the Simulator
```sh
./gradlew simulateJava
```

### Sim Tests
```sh
./gradlew simTest                                       # Everything below, takes about 2 minutes
./gradlew simAuto -Pauto="Left Fire First" -Pred=true   # One auto
./gradlew simVision                                     # Cameras fix a wrong starting pose
./gradlew simTeleop                                     # Driving and aiming on both alliances
```

## Autos
Autos use [Choreo](https://choreo.autos). Open `src/main/deploy/choreo/Atlas.chor` in Choreo 2026.0.3 to edit the trajectories, then regenerate them and run `./gradlew simTest`.
- The robot config in `Atlas.chor` is also stand-in values (TODO)
- Event markers run the commands in `RobotContainer.configureChoreoEvents()`
- Path gains can be tuned live under `/Tunable/Choreo/`

## Code Outline
Code outline for `src/main/java/frc/robot`

### `constants`
All constant values
- **AutoConstants.java** - Choreo path following gains
- **Constants.java** - Global constants (hub location, loop time, shot distances)
- **FlywheelConstants.java** - PID gains, motion magic parameters, and current limits for flywheel and hood motors
- **IndexerConstants.java** - Motor configuration for note indexing system
- **IntakeConstants.java** - Pivot and roller motor settings for ground intake mechanism
- **LEDConstants.java** - PWM port and strip length for addressable LEDs
- **OperatorConstants.java** - Controller ports, joystick deadband, and teleop speeds
- **PVConstants.java** - PhotonVision AprilTag field layout and vision standard deviations
- **SwerveConstants.java** - CAN IDs, gear ratios, encoder offsets, and gains for the swerve drive
- **TrenchConstants.java** - Field dimensions, path names, and motion constraints for trench driving
- **TurretConstants.java** - PID gains, angle limits, and encoder settings for turret rotation

### Main Files
- **Main.java** - Entry point for the robot program
- **Robot.java** - Main robot class with periodic methods and autonomous/teleop initialization
- **RobotContainer.java** - Binds controllers to commands and configures all subsystems

### `subsystems`
Robot subsystems that control physical mechanisms
- **FlywheelSubsystem.java** - Controls shooter flywheel speed and hood angle with distance-based interpolation maps
- **IndexerSubsystem.java** - Feeds notes from intake mechanism to the shooter
- **IntakeSubsystem.java** - Deploys and retracts the intake arm, runs roller to collect notes from the ground
- **LEDSubsystem.java** - Controls addressable LED strip with pattern-based status indicators
- **PDHSubsystem.java** - Manages the Power Distribution Hub switchable channel and logging
- **PhotonVisionSubsystem.java** - Processes AprilTag detection data for robot pose estimation
- **SwerveSubsystem.java** - Swerve drive control with field-relative driving, odometry, and Choreo path following
- **TurretSubsystem.java** - Rotates turret to aim at targets with auto-tracking capability

### `utils`
Utility classes for calculations and data structures
- **GameHelpers.java** - Helper methods for game-specific logic and calculations
- **ShootOnTheMove.java** - Computes shot parameters for a moving robot using time-of-flight recursion
- **ShotParameters.java** - Distance-keyed interpolation map of flywheel speed, hood angle, and time-of-flight values
- **VisionData.java** - Data structures and interfaces for vision pose estimates

## Dependencies
- **ChoreoLib** - Trajectories and autonomous routines
- **PhotonLib** - Vision processing with PhotonVision
- **REVLib** - REV Robotics motor controllers
- **Phoenix5/Phoenix6** - CTRE motor controllers
- **DogLog** - Advanced logging framework

## Contributing
All contributions are welcome! To get started:
1. Clone the repo
```sh
# Fork https://github.com/FRC-3329/Atlas-II.git
git clone https://github.com/YOUR_USERNAME/Atlas-II.git
```
2. Add your feature
```sh
git checkout -b feature-name
git add .
git commit -m "feat: my amazing feature"
```
3. Push
```sh
git push -u origin feature-name
```
Then make a [pull request!](https://github.com/FRC-3329/Atlas-II/compare)

## Issues
If you find an issue, please check [existing issues](https://github.com/FRC-3329/Atlas-II/issues) first. If your issue is not already filed, feel free to [make one!](https://github.com/FRC-3329/Atlas-II/issues/new)

## Source Code License
This project uses the [WPILib license](./WPILib-License.md)
