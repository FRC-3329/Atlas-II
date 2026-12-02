package frc.robot;

import java.lang.reflect.Field;
import java.lang.reflect.Method;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.IterativeRobotBase;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.subsystems.SwerveSubsystem;

/**
 * Runs the robot code in simulation without a window, one 20 ms loop at a time.
 * Time is paced to the wall clock because CTRE's simulated devices run in real time.
 */
final class SimHarness {
    static final double LOOP_SECONDS = 0.02;
    private static final double PHYSICS_STEP_SECONDS = 0.004;

    final Robot robot;
    final RobotContainer container;
    final SwerveSubsystem drivebase;
    private final Method loopFunc;
    private long wallClockStart;
    private double simSecondsElapsed = 0;

    SimHarness(boolean red) throws ReflectiveOperationException {
        HAL.initialize(500, 0);
        SimHooks.pauseTiming();
        setAlliance(red);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();

        robot = new Robot();
        robot.robotInit();
        loopFunc = IterativeRobotBase.class.getDeclaredMethod("loopFunc");
        loopFunc.setAccessible(true);
        container = (RobotContainer) field(robot, Robot.class, "m_robotContainer");
        drivebase = (SwerveSubsystem) field(container, RobotContainer.class, "drivebase");
        wallClockStart = System.nanoTime();
    }

    void setAlliance(boolean red) {
        DriverStationSim.setAllianceStationId(red ? AllianceStationID.Red1 : AllianceStationID.Blue1);
        DriverStationSim.notifyNewData();
    }

    void setMode(boolean enabled, boolean autonomous) {
        DriverStationSim.setAutonomous(autonomous);
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
    }

    void step(int loops) throws Exception {
        for (int i = 0; i < loops; i++) {
            loopFunc.invoke(robot);

            for (double t = 0; t < LOOP_SECONDS - 1e-9; t += PHYSICS_STEP_SECONDS) {
                // Async because TimedRobot's notifier never starts, so there's nothing to wait on
                SimHooks.stepTimingAsync(PHYSICS_STEP_SECONDS);
                simSecondsElapsed += PHYSICS_STEP_SECONDS;
                long target = wallClockStart + (long) (simSecondsElapsed * 1e9);
                while (System.nanoTime() < target) {
                    Thread.sleep(0, 200_000);
                }
            }
        }
    }

    void stepSeconds(double seconds) throws Exception {
        step((int) Math.round(seconds / LOOP_SECONDS));
    }

    void selectAuto(String name) {
        NetworkTableInstance.getDefault().getTable("SmartDashboard").getSubTable("Auto Chooser")
                .getEntry("selected").setString(name);
    }

    static Object field(Object target, Class<?> type, String name) throws ReflectiveOperationException {
        Field field = type.getDeclaredField(name);
        field.setAccessible(true);
        return field.get(target);
    }

    static void setField(Object target, Class<?> type, String name, Object value)
            throws ReflectiveOperationException {
        Field field = type.getDeclaredField(name);
        field.setAccessible(true);
        field.set(target, value);
    }

    static String format(Pose2d pose) {
        return String.format("(%.2f, %.2f, %.0f°)", pose.getX(), pose.getY(), pose.getRotation().getDegrees());
    }
}
