package frc.robot;

import frc.robot.constants.AutoConstants;
import frc.robot.constants.OperatorConstants;
import frc.robot.constants.PVConstants;
import frc.robot.subsystems.FlywheelSubsystem;
import frc.robot.subsystems.IndexerSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.LEDSubsystem;
import frc.robot.subsystems.PDHSubsystem;
import frc.robot.subsystems.PhotonVisionSubsystem;
import frc.robot.subsystems.SwerveSubsystem;
import frc.robot.subsystems.TurretSubsystem;
import frc.robot.utils.GameHelpers;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;

import choreo.auto.AutoChooser;
import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;

import dev.doglog.DogLog;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

public class RobotContainer {
    private final SwerveSubsystem drivebase = new SwerveSubsystem();

    // While these cameras aren't referenced directly, they still need to be initalized in the RobotContainer
    @SuppressWarnings("unused")
    private final PhotonVisionSubsystem blueCam = new PhotonVisionSubsystem("Blue_cam",
            PVConstants.A_ROBOT_TO_CAMERA, drivebase::addVisionMeasurement);
    @SuppressWarnings("unused")
    private final PhotonVisionSubsystem redCam = new PhotonVisionSubsystem("Red_cam",
            PVConstants.C_ROBOT_TO_CAMERA, drivebase::addVisionMeasurement);
    @SuppressWarnings("unused")
    private final PhotonVisionSubsystem yellowCam = new PhotonVisionSubsystem("Yellow_cam",
            PVConstants.D_ROBOT_TO_CAMERA, drivebase::addVisionMeasurement);

    private final GameHelpers gameHelpers;

    private final FlywheelSubsystem flywheel;
    private final IndexerSubsystem indexer = new IndexerSubsystem();
    private final IntakeSubsystem intake = new IntakeSubsystem();
    private final TurretSubsystem turret;

    @SuppressWarnings("unused")
    private final PDHSubsystem pdh = new PDHSubsystem();
    private final LEDSubsystem leds = new LEDSubsystem();

    private final CommandXboxController driverController = new CommandXboxController(
            OperatorConstants.kDriverControllerPort);

    private final AutoFactory autoFactory;
    private final AutoChooser autoChooser;

    public RobotContainer() {
        gameHelpers = new GameHelpers(drivebase::getPose, drivebase::getRobotVelocity);
        flywheel = new FlywheelSubsystem(gameHelpers::getShotParameters);
        turret = new TurretSubsystem(drivebase::getPose, gameHelpers::getVirtualTargetFieldAngle);

        autoFactory = drivebase.createAutoFactory();
        configureChoreoEvents();

        drivebase.resetOdometry(new Pose2d(1, 1, Rotation2d.kZero));
        // Coast during setup so the robot can be pushed into position
        setMotorBrake(false);
        // Holding B turns the shooter (the back of the robot) toward the hub
        drivebase.setDefaultCommand(drivebase.driveCommand(
                () -> -driverController.getLeftY(),
                () -> -driverController.getLeftX(),
                () -> -driverController.getRightX(),
                driverController.b(),
                gameHelpers::getVirtualTargetTranslation,
                Rotation2d.k180deg));

        // Signal readiness to the driver so they know when to shoot
        leds.configureLEDs(() -> turret.isAutoTrackingEnabled()
                && turret.isOnTarget()
                && gameHelpers.isValidShotDistance());

        autoChooser = new AutoChooser("None");
        autoChooser.addRoutine("Left Fire First",
                () -> fireFirstRoutine("Left Fire First", "LeftFireFirst", "LeftSweepBack"));
        autoChooser.addRoutine("Right Fire First",
                () -> fireFirstRoutine("Right Fire First", "RightFireFirst", "RightSweepBack"));
        autoChooser.addCmd("Shoot in Place", () -> Commands.parallel(
                intake.lower().andThen(shoot()),
                turret.autoTrack())
                .withTimeout(6.0)
                .andThen(Commands.sequence(
                        flywheel.stop(), indexer.stop(), intake.stop(),
                        turret.stopAutoTracking())));
        SmartDashboard.putData("Auto Chooser", autoChooser);

        configureBindings();
    }

    /** Provides haptic feedback to alert the driver of state changes. */
    private Command rumbleControllers(double strength, double duration) {
        return Commands
                .run(() -> {
                    driverController.setRumble(RumbleType.kBothRumble, strength);
                })
                .withTimeout(duration)
                .andThen(() -> {
                    driverController.setRumble(RumbleType.kBothRumble, 0);
                })
                .withName("RumbleControllers");
    }

    /** Commands that Choreo event markers can reference by name. */
    private void configureChoreoEvents() {
        bindAutoEvent("IntakeGamePiece", intake.intakeForward());
        bindAutoEvent("RaiseIntake", intake.raise());
        bindAutoEvent("KickIntake", intake.kick());
        bindAutoEvent("LowerIntake", intake.lower());
        bindAutoEvent("EjectGamePiece", Commands.parallel(
                intake.intakeBackward(),
                indexer.feedBackwards()));
        bindAutoEvent("Shoot", shoot());
        bindAutoEvent("StopFlywheel", flywheel.stop());
        bindAutoEvent("StopIndexer", indexer.stop());
        bindAutoEvent("StopIntake", intake.stop());
        bindAutoEvent("AutoTrackTurret", turret.autoTrack());
    }

    /** Stops when auto ends so nothing keeps running into teleop. */
    private void bindAutoEvent(String name, Command command) {
        autoFactory.bind(name, command.onlyWhile(DriverStation::isAutonomousEnabled).withName(name));
    }

    /** Shoots the preload, intakes along the center line, then comes back and shoots. */
    private AutoRoutine fireFirstRoutine(String name, String toCenterTrajectory, String sweepBackTrajectory) {
        AutoRoutine routine = autoFactory.newRoutine(name);
        AutoTrajectory toCenter = routine.trajectory(toCenterTrajectory);
        AutoTrajectory sweepBack = routine.trajectory(sweepBackTrajectory);

        // Nothing else puts the simulated robot on its starting spot
        boolean resetOdometry = AutoConstants.RESET_ODOMETRY || RobotBase.isSimulation();

        // asProxy() prevents the event marker commands from interrupting this sequence
        routine.active().onTrue(Commands.sequence(
                resetOdometry ? toCenter.resetOdometry() : Commands.none(),
                intake.lower().asProxy(),
                shootFor(3.0),
                flywheel.stop().asProxy(),
                indexer.stop().asProxy(),
                intake.stop().asProxy(),
                toCenter.cmd(),
                sweepBack.cmd(),
                drivebase.stop(),
                shootFor(20.0))
                .onlyWhile(routine.active())
                .withName(name + " Sequence"));
        return routine;
    }

    private Command shootFor(double seconds) {
        return Commands.race(
                turret.autoTrack().asProxy(),
                shoot().asProxy(),
                Commands.waitSeconds(seconds));
    }

    /** Button bindings - see CONTROLLER.md for the full layout diagram. */
    private void configureBindings() {
        driverController.leftTrigger(0.5)
                .whileTrue(intake.intakeForward());
        driverController.rightTrigger(0.5)
                .whileTrue(shoot());

        driverController.leftBumper().whileTrue(indexer.feedBackwards().alongWith(intake.intakeBackward()));
        driverController.rightBumper()
                .onTrue(intake.kick())
                .onFalse(intake.lower());

        driverController.a()
                .whileTrue(indexer.feedBackwards());
        // b is bound to swerve aiming above
        driverController.x()
                .whileTrue(drivebase.lockWheels());
        // Rumble confirms the toggle so the driver doesn't have to check the dashboard
        driverController.y()
                .onTrue(flywheel.toggleVaryingRPM()
                        .andThen(rumbleControllers(0.5, 0.25)));

        driverController.povDown()
                .onTrue(intake.lower());
        driverController.povLeft()
                .whileTrue(turret.moveLeft());
        driverController.povRight()
                .whileTrue(turret.moveRight());

        driverController.start()
                .onTrue(turret.autoTrack());
        driverController.back()
                .onTrue(turret.stopAutoTracking());

        // Warn the driver that the goal is about to switch so they can reposition
        // new Trigger(() -> DriverStation.isTeleop() &&
        // gameHelpers.isPhaseShiftImminent())
        // .onTrue(rumbleControllers(1.0, 1.0));
    }

    public void setMotorBrake(boolean brake) {
        drivebase.setMotorBrake(brake);
    }

    public Pose2d getSimPose() {
        return drivebase.getSimPose();
    }

    /**
     * Spins up the flywheel while simultaneously waiting for target speed,
     * then feeds fuel through the indexer and intake.
     * <p>
     * Falls back to a fixed RPM/angle when varying RPM is disabled
     * (e.g. PhotonVision offline, so distance is unknown).
     */
    public Command shoot() {
        return Commands.parallel(
                Commands.either(flywheel.shoot(), flywheel.shoot(RPM.of(1600.0), Degrees.of(10.0)),
                        flywheel::isVaryingRPMEnabled),
                Commands.waitUntil(flywheel::isAtSpeed).withTimeout(0.4)
                        .andThen(indexer.smartFeed().alongWith(intake.intakeForward())));
    }

    public Command getTurretAutoTrack() {
        return turret.autoTrack();
    }

    public Command getAutonomousCommand() {
        Command auton = autoChooser.selectedCommand();
        DogLog.log("Robot/AutoSelected", auton.getName());
        return auton;
    }
}
