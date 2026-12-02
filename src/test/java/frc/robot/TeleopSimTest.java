package frc.robot;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import frc.robot.utils.GameHelpers;

/**
 * Drives with a simulated controller and checks that the left stick is relative
 * to our alliance wall, the right stick turns, and holding B aims at the hub.
 * <p>
 * {@code ./gradlew simTeleop}
 */
class TeleopSimTest {
    private static final int PORT = 0;

    @Test
    void drivesAndAims() throws Exception {
        SimHarness sim = new SimHarness(false);
        GameHelpers gameHelpers = (GameHelpers) SimHarness.field(sim.container, RobotContainer.class, "gameHelpers");
        DriverStationSim.setJoystickAxisCount(PORT, 6);
        DriverStationSim.setJoystickButtonCount(PORT, 10);
        DriverStationSim.setJoystickPOVCount(PORT, 1);
        DriverStationSim.notifyNewData();
        sim.step(25);

        for (boolean red : new boolean[] { false, true }) {
            String alliance = red ? "red" : "blue";
            sim.setMode(false, false);
            sim.setAlliance(red);
            sim.drivebase.resetOdometry(new Pose2d(8.27, 5.5, Rotation2d.kZero));
            sim.step(10);
            sim.setMode(true, false);
            sim.step(5);

            // Forward should drive away from our alliance wall
            Pose2d start = sim.drivebase.getPose();
            setAxis(XboxController.Axis.kLeftY, -1.0);
            sim.stepSeconds(1.0);
            setAxis(XboxController.Axis.kLeftY, 0.0);
            sim.stepSeconds(0.5);
            Translation2d moved = sim.drivebase.getPose().getTranslation().minus(start.getTranslation());
            System.out.printf("%s: left stick forward moved (%.2f, %.2f) m%n", alliance, moved.getX(), moved.getY());
            double awayFromWall = red ? -moved.getX() : moved.getX();
            assertTrue(awayFromWall > 1.0, alliance + ": forward should drive away from our alliance wall");
            assertTrue(Math.abs(moved.getY()) < 0.1, alliance + ": forward shouldn't drift sideways");

            // Right stick left should turn counter-clockwise
            double headingBefore = sim.drivebase.getPose().getRotation().getDegrees();
            setAxis(XboxController.Axis.kRightX, -1.0);
            sim.stepSeconds(0.25);
            setAxis(XboxController.Axis.kRightX, 0.0);
            sim.stepSeconds(0.25);
            double turned = sim.drivebase.getPose().getRotation().getDegrees() - headingBefore;
            System.out.printf("%s: right stick left turned %.1f°%n", alliance, turned);
            assertTrue(turned > 20, alliance + ": right stick left should turn counter-clockwise");

            // Holding B should point the back of the robot (the shooter) at the hub
            setButton(XboxController.Button.kB, true);
            sim.stepSeconds(2.0);
            Pose2d pose = sim.drivebase.getPose();
            Rotation2d expected = gameHelpers.getVirtualTargetTranslation().minus(pose.getTranslation()).getAngle()
                    .plus(Rotation2d.k180deg);
            double aimError = Math.abs(pose.getRotation().minus(expected).getDegrees());
            System.out.printf("%s: aiming faces %.1f°, want %.1f° (%.1f° off), target %s%n", alliance,
                    pose.getRotation().getDegrees(), expected.getDegrees(), aimError,
                    gameHelpers.getVirtualTargetTranslation());
            setButton(XboxController.Button.kB, false);
            sim.step(5);
            assertTrue(aimError < 3.0, alliance + ": holding B should point the shooter at the hub");
        }
    }

    private static void setAxis(XboxController.Axis axis, double value) {
        DriverStationSim.setJoystickAxis(PORT, axis.value, value);
        DriverStationSim.notifyNewData();
    }

    private static void setButton(XboxController.Button button, boolean pressed) {
        DriverStationSim.setJoystickButton(PORT, button.value, pressed);
        DriverStationSim.notifyNewData();
    }
}
