package frc.robot;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;

/**
 * Starts the pose estimate in the wrong place and checks that the simulated
 * cameras fix it while disabled, like they do before a match.
 * <p>
 * {@code ./gradlew simVision}
 */
class VisionSimTest {
    @Test
    void camerasLocalizeTheRobot() throws Exception {
        SimHarness sim = new SimHarness(false);
        sim.step(25);

        // Somewhere the cameras can see tags, then move only the estimate
        Pose2d truePose = new Pose2d(2.5, 2.0, Rotation2d.fromDegrees(30));
        sim.drivebase.resetOdometry(truePose);
        sim.step(5);
        Pose2d wrongEstimate = truePose.plus(new Transform2d(0.6, -0.4, Rotation2d.fromDegrees(8)));
        sim.drivebase.resetPose(wrongEstimate);
        sim.step(1);

        double startError = error(sim);
        System.out.printf("True pose %s, estimate %s (%.3f m off)%n", SimHarness.format(truePose),
                SimHarness.format(sim.drivebase.getPose()), startError);
        assertTrue(startError > 0.5, "The estimate should start off the true pose");

        for (int second = 1; second <= 5; second++) {
            sim.stepSeconds(1.0);
            System.out.printf("  after %d s: estimate %s, %.3f m and %.1f° off%n", second,
                    SimHarness.format(sim.drivebase.getPose()), error(sim), headingError(sim));
        }

        assertTrue(error(sim) < 0.05, String.format("Vision should localize within 5 cm, was %.3f m", error(sim)));
        assertTrue(headingError(sim) < 2.0,
                String.format("Vision should fix the heading within 2°, was %.1f°", headingError(sim)));
    }

    private static double error(SimHarness sim) {
        return sim.drivebase.getPose().getTranslation()
                .getDistance(sim.drivebase.getSimPose().getTranslation());
    }

    private static double headingError(SimHarness sim) {
        return Math.abs(sim.drivebase.getPose().getRotation()
                .minus(sim.drivebase.getSimPose().getRotation()).getDegrees());
    }
}
