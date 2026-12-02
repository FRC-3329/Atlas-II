package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Volts;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.DriveMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstantsFactory;
import com.ctre.phoenix6.swerve.SwerveRequest;

import choreo.Choreo.TrajectoryLogger;
import choreo.auto.AutoFactory;
import choreo.trajectory.SwerveSample;
import dev.doglog.DogLog;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.constants.AutoConstants;
import frc.robot.constants.OperatorConstants;
import frc.robot.constants.SwerveConstants;

public class SwerveSubsystem extends SwerveDrivetrain<TalonFX, TalonFX, CANcoder> implements Subsystem {
    private static final double MAX_SPEED = (RobotBase.isReal() ? SwerveConstants.MAX_SPEED
            : SwerveConstants.Sim.MAX_SPEED).in(MetersPerSecond);
    private static final double MAX_ANGULAR_SPEED = OperatorConstants.MAX_ANGULAR_SPEED.in(RadiansPerSecond);

    /** CTRE recommends running the sim faster than the robot loop so its PID stays stable. */
    private static final double SIM_LOOP_PERIOD = 0.004; // seconds

    private final SwerveRequest.FieldCentric driveRequest = new SwerveRequest.FieldCentric()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    private final SwerveRequest.FieldCentricFacingAngle aimRequest = new SwerveRequest.FieldCentricFacingAngle()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    private final SwerveRequest.ApplyFieldSpeeds pathRequest = new SwerveRequest.ApplyFieldSpeeds()
            .withDriveRequestType(DriveRequestType.Velocity);
    private final SwerveRequest.ApplyRobotSpeeds stopRequest = new SwerveRequest.ApplyRobotSpeeds();
    private final SwerveRequest.SwerveDriveBrake lockRequest = new SwerveRequest.SwerveDriveBrake();

    private final SwerveRequest.SysIdSwerveTranslation translationSysIdRequest = new SwerveRequest.SysIdSwerveTranslation();
    private final SwerveRequest.SysIdSwerveSteerGains steerSysIdRequest = new SwerveRequest.SysIdSwerveSteerGains();
    private final SwerveRequest.SysIdSwerveRotation rotationSysIdRequest = new SwerveRequest.SysIdSwerveRotation();

    private final PIDController xController;
    private final PIDController yController;
    private final PIDController thetaController;

    private final SysIdRoutine translationSysIdRoutine;
    private final SysIdRoutine steerSysIdRoutine;
    private final SysIdRoutine rotationSysIdRoutine;

    private boolean hasAppliedOperatorPerspective = false;
    /** Camera frames from before this were taken at the old pose. */
    private double lastPoseResetTime = Double.NEGATIVE_INFINITY;

    private Notifier simNotifier;
    private double lastSimTime;
    /** Where the simulated robot actually is, since the pose estimate can be wrong. */
    private SwerveDriveOdometry simOdometry;

    public SwerveSubsystem() {
        super(TalonFX::new, TalonFX::new, CANcoder::new, createDrivetrainConstants(), createModuleConstants());
        CommandScheduler.getInstance().registerSubsystem(this);

        // The real gains are still 0, so the sim uses stand-ins
        if (RobotBase.isReal()) {
            xController = new PIDController(AutoConstants.Translation.kP, AutoConstants.Translation.kI,
                    AutoConstants.Translation.kD);
            yController = new PIDController(AutoConstants.Translation.kP, AutoConstants.Translation.kI,
                    AutoConstants.Translation.kD);
            thetaController = new PIDController(AutoConstants.Rotation.kP, AutoConstants.Rotation.kI,
                    AutoConstants.Rotation.kD);
            aimRequest.withHeadingPID(SwerveConstants.Aim.kP, SwerveConstants.Aim.kI, SwerveConstants.Aim.kD);
        } else {
            xController = new PIDController(AutoConstants.Sim.TRANSLATION_kP, 0.0, 0.0);
            yController = new PIDController(AutoConstants.Sim.TRANSLATION_kP, 0.0, 0.0);
            thetaController = new PIDController(AutoConstants.Sim.ROTATION_kP, 0.0, 0.0);
            aimRequest.withHeadingPID(SwerveConstants.Sim.AIM_kP, 0.0, 0.0);
        }
        thetaController.enableContinuousInput(-Math.PI, Math.PI);

        // DogLog tunables for tuning path following without redeploying
        DogLog.tunable("Choreo/Translation/kP", xController.getP(), (kP) -> {
            xController.setP(kP);
            yController.setP(kP);
        });
        DogLog.tunable("Choreo/Translation/kI", xController.getI(), (kI) -> {
            xController.setI(kI);
            yController.setI(kI);
        });
        DogLog.tunable("Choreo/Translation/kD", xController.getD(), (kD) -> {
            xController.setD(kD);
            yController.setD(kD);
        });
        DogLog.tunable("Choreo/Rotation/kP", thetaController.getP(), thetaController::setP);
        DogLog.tunable("Choreo/Rotation/kI", thetaController.getI(), thetaController::setI);
        DogLog.tunable("Choreo/Rotation/kD", thetaController.getD(), thetaController::setD);

        translationSysIdRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(
                        null,
                        Volts.of(4), // keeps the robot from running away
                        null,
                        (state) -> {
                            SignalLogger.writeString("SysIdTranslation_State", state.toString());
                        }),
                new SysIdRoutine.Mechanism(
                        (volts) -> {
                            setControl(translationSysIdRequest.withVolts(volts));
                        },
                        null,
                        this));

        steerSysIdRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(
                        null,
                        Volts.of(7),
                        null,
                        (state) -> {
                            SignalLogger.writeString("SysIdSteer_State", state.toString());
                        }),
                new SysIdRoutine.Mechanism(
                        (volts) -> {
                            setControl(steerSysIdRequest.withVolts(volts));
                        },
                        null,
                        this));

        // SysId only understands volts, so the rotation rate (rad/s) is logged as volts
        rotationSysIdRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(
                        Volts.of(Math.PI / 6).per(Second),
                        Volts.of(Math.PI),
                        null,
                        (state) -> {
                            SignalLogger.writeString("SysIdRotation_State", state.toString());
                        }),
                new SysIdRoutine.Mechanism(
                        (output) -> {
                            setControl(rotationSysIdRequest.withRotationalRate(output.in(Volts)));
                            SignalLogger.writeDouble("Rotational_Rate", output.in(Volts));
                        },
                        null,
                        this));

        if (Utils.isSimulation()) {
            SwerveDriveState state = getState();
            simOdometry = new SwerveDriveOdometry(getKinematics(), state.RawHeading, state.ModulePositions,
                    state.Pose);
            startSimThread();
        }

        SmartDashboard.putData("ZeroGyro", zeroGyro().withName("Zero Gyro"));
    }

    private static SwerveDrivetrainConstants createDrivetrainConstants() {
        // CTRE can't build a drivetrain with a 0 gear ratio, so stop with a clear message instead of its error
        if (RobotBase.isReal()
                && (SwerveConstants.Drive.GEAR_RATIO == 0.0 || SwerveConstants.Steer.GEAR_RATIO == 0.0)) {
            String message = "SwerveConstants are still 0. Fill them in from Tuner X's Swerve Project Generator.";
            DriverStation.reportError(message, false);
            throw new IllegalStateException(message);
        }

        return new SwerveDrivetrainConstants()
                .withCANBusName(SwerveConstants.CAN_BUS)
                .withPigeon2Id(RobotBase.isReal() ? SwerveConstants.PIGEON_ID : SwerveConstants.Sim.PIGEON_ID);
    }

    private static SwerveModuleConstants<?, ?, ?>[] createModuleConstants() {
        if (RobotBase.isSimulation()) {
            return createSimModuleConstants();
        }

        SwerveModuleConstantsFactory<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> factory = createModuleFactory()
                .withDriveMotorGains(new Slot0Configs()
                        .withKP(SwerveConstants.Drive.kP)
                        .withKI(SwerveConstants.Drive.kI)
                        .withKD(SwerveConstants.Drive.kD)
                        .withKS(SwerveConstants.Drive.kS)
                        .withKV(SwerveConstants.Drive.kV))
                .withSteerMotorGains(new Slot0Configs()
                        .withKP(SwerveConstants.Steer.kP)
                        .withKI(SwerveConstants.Steer.kI)
                        .withKD(SwerveConstants.Steer.kD)
                        .withKS(SwerveConstants.Steer.kS)
                        .withKV(SwerveConstants.Steer.kV)
                        .withKA(SwerveConstants.Steer.kA)
                        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign))
                .withDriveMotorGearRatio(SwerveConstants.Drive.GEAR_RATIO)
                .withSteerMotorGearRatio(SwerveConstants.Steer.GEAR_RATIO)
                .withCouplingGearRatio(SwerveConstants.Drive.COUPLE_RATIO)
                .withWheelRadius(SwerveConstants.Drive.WHEEL_RADIUS)
                .withSlipCurrent(SwerveConstants.Drive.SLIP_CURRENT)
                .withSpeedAt12Volts(SwerveConstants.MAX_SPEED)
                .withSteerMotorInitialConfigs(createSteerConfig(SwerveConstants.Steer.CURRENT_LIMIT));

        return new SwerveModuleConstants<?, ?, ?>[] {
                factory.createModuleConstants(
                        SwerveConstants.FrontLeft.STEER_MOTOR_ID,
                        SwerveConstants.FrontLeft.DRIVE_MOTOR_ID,
                        SwerveConstants.FrontLeft.ENCODER_ID,
                        SwerveConstants.FrontLeft.ENCODER_OFFSET,
                        SwerveConstants.FrontLeft.X,
                        SwerveConstants.FrontLeft.Y,
                        SwerveConstants.Drive.LEFT_INVERTED,
                        SwerveConstants.FrontLeft.STEER_INVERTED,
                        SwerveConstants.FrontLeft.ENCODER_INVERTED),
                factory.createModuleConstants(
                        SwerveConstants.FrontRight.STEER_MOTOR_ID,
                        SwerveConstants.FrontRight.DRIVE_MOTOR_ID,
                        SwerveConstants.FrontRight.ENCODER_ID,
                        SwerveConstants.FrontRight.ENCODER_OFFSET,
                        SwerveConstants.FrontRight.X,
                        SwerveConstants.FrontRight.Y,
                        SwerveConstants.Drive.RIGHT_INVERTED,
                        SwerveConstants.FrontRight.STEER_INVERTED,
                        SwerveConstants.FrontRight.ENCODER_INVERTED),
                factory.createModuleConstants(
                        SwerveConstants.BackLeft.STEER_MOTOR_ID,
                        SwerveConstants.BackLeft.DRIVE_MOTOR_ID,
                        SwerveConstants.BackLeft.ENCODER_ID,
                        SwerveConstants.BackLeft.ENCODER_OFFSET,
                        SwerveConstants.BackLeft.X,
                        SwerveConstants.BackLeft.Y,
                        SwerveConstants.Drive.LEFT_INVERTED,
                        SwerveConstants.BackLeft.STEER_INVERTED,
                        SwerveConstants.BackLeft.ENCODER_INVERTED),
                factory.createModuleConstants(
                        SwerveConstants.BackRight.STEER_MOTOR_ID,
                        SwerveConstants.BackRight.DRIVE_MOTOR_ID,
                        SwerveConstants.BackRight.ENCODER_ID,
                        SwerveConstants.BackRight.ENCODER_OFFSET,
                        SwerveConstants.BackRight.X,
                        SwerveConstants.BackRight.Y,
                        SwerveConstants.Drive.RIGHT_INVERTED,
                        SwerveConstants.BackRight.STEER_INVERTED,
                        SwerveConstants.BackRight.ENCODER_INVERTED)
        };
    }

    private static SwerveModuleConstants<?, ?, ?>[] createSimModuleConstants() {
        SwerveModuleConstantsFactory<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> factory = createModuleFactory()
                .withDriveMotorGains(new Slot0Configs()
                        .withKP(SwerveConstants.Sim.DRIVE_kP)
                        .withKV(SwerveConstants.Sim.DRIVE_kV))
                .withSteerMotorGains(new Slot0Configs()
                        .withKP(SwerveConstants.Sim.STEER_kP)
                        .withKD(SwerveConstants.Sim.STEER_kD)
                        .withKS(SwerveConstants.Sim.STEER_kS)
                        .withKV(SwerveConstants.Sim.STEER_kV)
                        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign))
                .withDriveMotorGearRatio(SwerveConstants.Sim.DRIVE_GEAR_RATIO)
                .withSteerMotorGearRatio(SwerveConstants.Sim.STEER_GEAR_RATIO)
                .withCouplingGearRatio(SwerveConstants.Sim.COUPLE_RATIO)
                .withWheelRadius(SwerveConstants.Sim.WHEEL_RADIUS)
                .withSlipCurrent(SwerveConstants.Sim.SLIP_CURRENT)
                .withSpeedAt12Volts(SwerveConstants.Sim.MAX_SPEED)
                .withSteerMotorInitialConfigs(createSteerConfig(SwerveConstants.Sim.STEER_CURRENT_LIMIT));

        Distance offset = SwerveConstants.Sim.MODULE_OFFSET;
        return new SwerveModuleConstants<?, ?, ?>[] {
                createSimModule(factory, 0, offset, offset, false),
                createSimModule(factory, 1, offset, offset.unaryMinus(), true),
                createSimModule(factory, 2, offset.unaryMinus(), offset, false),
                createSimModule(factory, 3, offset.unaryMinus(), offset.unaryMinus(), true)
        };
    }

    private static SwerveModuleConstants<?, ?, ?> createSimModule(
            SwerveModuleConstantsFactory<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> factory,
            int index,
            Distance x,
            Distance y,
            boolean driveInverted) {
        return factory.createModuleConstants(
                SwerveConstants.Sim.STEER_MOTOR_IDS[index],
                SwerveConstants.Sim.DRIVE_MOTOR_IDS[index],
                SwerveConstants.Sim.ENCODER_IDS[index],
                Rotations.zero(),
                x,
                y,
                driveInverted,
                false,
                false);
    }

    /** Settings shared by the real and simulated modules. */
    private static SwerveModuleConstantsFactory<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> createModuleFactory() {
        return new SwerveModuleConstantsFactory<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>()
                // TODO: TorqueCurrentFOC and FusedCANcoder are better if we get Phoenix Pro
                .withDriveMotorClosedLoopOutput(ClosedLoopOutputType.Voltage)
                .withSteerMotorClosedLoopOutput(ClosedLoopOutputType.Voltage)
                .withFeedbackSource(SteerFeedbackType.RemoteCANcoder)
                .withDriveMotorType(DriveMotorArrangement.TalonFX_Integrated)
                .withSteerMotorType(SteerMotorArrangement.TalonFX_Integrated)
                .withDriveMotorInitialConfigs(new TalonFXConfiguration())
                .withEncoderInitialConfigs(new CANcoderConfiguration())
                // Only used by CTRE's simulation
                .withSteerInertia(SwerveConstants.Sim.STEER_INERTIA)
                .withDriveInertia(SwerveConstants.Sim.DRIVE_INERTIA)
                .withSteerFrictionVoltage(SwerveConstants.Sim.STEER_FRICTION_VOLTAGE)
                .withDriveFrictionVoltage(SwerveConstants.Sim.DRIVE_FRICTION_VOLTAGE);
    }

    /** Steering doesn't need much torque, so its current is limited. */
    private static TalonFXConfiguration createSteerConfig(Current currentLimit) {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.CurrentLimits.StatorCurrentLimit = currentLimit.in(Amps);
        // Left off until the real limit is filled in, since 0 A would stop the wheels from steering
        config.CurrentLimits.StatorCurrentLimitEnable = currentLimit.in(Amps) > 0.0;
        return config;
    }

    private void startSimThread() {
        lastSimTime = Timer.getFPGATimestamp();

        // Uses FPGA time so the physics stays in sync with the robot code, even when tests step time by hand
        simNotifier = new Notifier(() -> {
            double now = Timer.getFPGATimestamp();
            double deltaTime = now - lastSimTime;
            lastSimTime = now;

            if (deltaTime > 0) {
                updateSimState(deltaTime, RobotController.getBatteryVoltage());
            }
        });
        simNotifier.setName("SwerveSim");
        simNotifier.startPeriodic(SIM_LOOP_PERIOD);
    }

    @Override
    public void periodic() {
        // Driving is relative to our alliance wall. Only changed while disabled so it can't flip mid-match
        if (!hasAppliedOperatorPerspective || DriverStation.isDisabled()) {
            DriverStation.getAlliance().ifPresent((alliance) -> {
                setOperatorPerspectiveForward(alliance == Alliance.Red ? Rotation2d.k180deg : Rotation2d.kZero);
                hasAppliedOperatorPerspective = true;
            });
        }

        SwerveDriveState state = getState();
        DogLog.log(getName() + "/Pose", state.Pose);
        DogLog.log(getName() + "/RobotVelocity", state.Speeds);
        DogLog.log(getName() + "/SwerveModuleStates", state.ModuleStates);
        DogLog.log(getName() + "/SwerveModuleTargets", state.ModuleTargets);
        DogLog.log(getName() + "/OdometryPeriod", state.OdometryPeriod);
        DogLog.log(getName() + "/FailedDaqs", state.FailedDaqs);

        if (simOdometry != null) {
            DogLog.log(getName() + "/SimPose", getSimPose());
        }
    }

    public Pose2d getPose() {
        return getState().Pose;
    }

    public ChassisSpeeds getRobotVelocity() {
        return getState().Speeds;
    }

    public Rotation2d getGyro() {
        return getState().RawHeading;
    }

    /** In simulation this also moves the simulated robot. */
    public void resetOdometry(Pose2d pose) {
        resetPose(pose);
        lastPoseResetTime = Timer.getFPGATimestamp();

        if (simOdometry != null) {
            SwerveDriveState state = getStateCopy();
            simOdometry.resetPosition(state.RawHeading, state.ModulePositions, pose);
            PhotonVisionSubsystem.resetSimulationPose(pose);
        }
    }

    /** Where the simulated robot actually is. Same as {@link #getPose()} on the real robot. */
    public Pose2d getSimPose() {
        if (simOdometry == null) {
            return getPose();
        }

        SwerveDriveState state = getStateCopy();
        return simOdometry.update(state.RawHeading, state.ModulePositions);
    }

    /**
     * Fuses a vision pose measurement into the Kalman filter.
     * Standard deviations control how much to trust vision vs. wheel odometry.
     */
    public void addVisionMeasurement(
            Pose3d visionMeasurement,
            double timestampSeconds,
            Matrix<N3, N1> stdDevs) {
        DogLog.time("Timing/Vision/AddMeasurementSeconds");

        // PhotonVisionSubsystem marks estimates it doesn't trust with MAX_VALUE,
        // and frames from before a pose reset would drag the pose back
        boolean rejected = stdDevs.get(0, 0) == Double.MAX_VALUE;
        if (!rejected && timestampSeconds >= lastPoseResetTime) {
            addVisionMeasurement(visionMeasurement.toPose2d(), timestampSeconds, stdDevs);
        }

        DogLog.timeEnd("Timing/Vision/AddMeasurementSeconds");
    }

    // CTRE's pose estimator has its own clock, so PhotonVision's FPGA timestamps are converted

    @Override
    public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double timestampSeconds) {
        super.addVisionMeasurement(visionRobotPoseMeters, Utils.fpgaToCurrentTime(timestampSeconds));
    }

    @Override
    public void addVisionMeasurement(
            Pose2d visionRobotPoseMeters,
            double timestampSeconds,
            Matrix<N3, N1> visionMeasurementStdDevs) {
        super.addVisionMeasurement(visionRobotPoseMeters, Utils.fpgaToCurrentTime(timestampSeconds),
                visionMeasurementStdDevs);
    }

    public Command applyRequest(Supplier<SwerveRequest> request) {
        return run(() -> setControl(request.get()));
    }

    /**
     * Drives relative to our alliance wall. While {@code aim} is held the robot
     * turns to face {@code aimTarget} instead of using the right stick.
     */
    public Command driveCommand(
            DoubleSupplier translationX,
            DoubleSupplier translationY,
            DoubleSupplier rotation,
            BooleanSupplier aim,
            Supplier<Translation2d> aimTarget,
            Rotation2d aimHeadingOffset) {
        return run(() -> {
            double speed = OperatorConstants.TRANSLATION_SCALE * MAX_SPEED;
            double vx = MathUtil.applyDeadband(translationX.getAsDouble(), OperatorConstants.DEADBAND) * speed;
            double vy = MathUtil.applyDeadband(translationY.getAsDouble(), OperatorConstants.DEADBAND) * speed;

            if (aim.getAsBoolean()) {
                Rotation2d heading = aimTarget.get().minus(getPose().getTranslation()).getAngle()
                        .plus(aimHeadingOffset);
                DogLog.log(getName() + "/AimHeading", heading);

                // The request adds the operator perspective, so take it back out
                setControl(aimRequest
                        .withVelocityX(vx)
                        .withVelocityY(vy)
                        .withTargetDirection(heading.minus(getOperatorForwardDirection())));
            } else {
                double omega = MathUtil.applyDeadband(rotation.getAsDouble(), OperatorConstants.DEADBAND)
                        * MAX_ANGULAR_SPEED;

                setControl(driveRequest
                        .withVelocityX(vx)
                        .withVelocityY(vy)
                        .withRotationalRate(omega));
            }
        }).withName("SwerveDrive");
    }

    /** Field-relative from the blue alliance wall. */
    public Command driveFieldOriented(Supplier<ChassisSpeeds> velocity) {
        SwerveRequest.ApplyFieldSpeeds request = new SwerveRequest.ApplyFieldSpeeds();
        return applyRequest(() -> request.withSpeeds(velocity.get()))
                .withName("SwerveDriveFieldOriented");
    }

    public void setMotorBrake(boolean brake) {
        configNeutralMode(brake ? NeutralModeValue.Brake : NeutralModeValue.Coast);
    }

    public Command zeroGyro() {
        return Commands
                .runOnce(this::seedFieldCentric)
                .andThen(Commands.waitSeconds(0.5))
                .ignoringDisable(true)
                .withName("SwerveZeroGyro");
    }

    /** Without this the last path request stays applied and the robot creeps. */
    public Command stop() {
        return runOnce(() -> setControl(stopRequest))
                .withName("SwerveStop");
    }

    /** Locks the wheels in an X formation so the robot can't be pushed. */
    public Command lockWheels() {
        return applyRequest(() -> lockRequest)
                .withName("SwerveLockWheels");
    }

    /** Follows the trajectory's speeds, corrected toward its pose, with Choreo's wheel forces as feedforward. */
    public void followTrajectory(SwerveSample sample) {
        Pose2d pose = getPose();

        ChassisSpeeds speeds = sample.getChassisSpeeds();
        speeds.vxMetersPerSecond += xController.calculate(pose.getX(), sample.x);
        speeds.vyMetersPerSecond += yController.calculate(pose.getY(), sample.y);
        speeds.omegaRadiansPerSecond += thetaController.calculate(pose.getRotation().getRadians(), sample.heading);

        setControl(pathRequest
                .withSpeeds(speeds)
                .withWheelForceFeedforwardsX(sample.moduleForcesX())
                .withWheelForceFeedforwardsY(sample.moduleForcesY()));

        DogLog.log("Choreo/TargetPose", sample.getPose());
        DogLog.log("Choreo/TranslationError", pose.getTranslation().getDistance(sample.getPose().getTranslation()));
        DogLog.log("Choreo/RotationErrorDegrees", sample.getPose().getRotation().minus(pose.getRotation()).getDegrees());
    }

    /** Loads trajectories from deploy/choreo and mirrors them for the red alliance. */
    public AutoFactory createAutoFactory() {
        TrajectoryLogger<SwerveSample> logger = (trajectory, starting) -> {
            // ChoreoLib passes the blue alliance version
            boolean red = DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red;
            Pose2d[] poses = (red ? trajectory.flipped() : trajectory).getPoses();

            DogLog.log("Choreo/Trajectory", starting ? poses : new Pose2d[0]);
            DogLog.log("Choreo/Active", starting);
            DogLog.log("Choreo/TrajectoryName", starting ? trajectory.name() : "");
        };

        return new AutoFactory(this::getPose, this::resetOdometry, this::followTrajectory, true, this, logger);
    }

    private Command sysIdCommand(SysIdRoutine routine) {
        return Commands.sequence(
                routine.quasistatic(SysIdRoutine.Direction.kForward),
                Commands.waitSeconds(1),
                routine.quasistatic(SysIdRoutine.Direction.kReverse),
                Commands.waitSeconds(1),
                routine.dynamic(SysIdRoutine.Direction.kForward),
                Commands.waitSeconds(1),
                routine.dynamic(SysIdRoutine.Direction.kReverse));
    }

    /** SysId characterization for the drive (wheel) motors. */
    public Command getDriveCharacterizationCommand() {
        return sysIdCommand(translationSysIdRoutine).withName("SwerveSysIdDrive");
    }

    /** SysId characterization for the angle (steering) motors. */
    public Command getAngleCharacterizationCommand() {
        return sysIdCommand(steerSysIdRoutine).withName("SwerveSysIdAngle");
    }

    /** SysId characterization for spinning in place, for the heading controllers. */
    public Command getRotationCharacterizationCommand() {
        return sysIdCommand(rotationSysIdRoutine).withName("SwerveSysIdRotation");
    }
}
