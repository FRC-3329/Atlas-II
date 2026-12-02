package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

import org.junit.jupiter.api.Test;

import choreo.Choreo.TrajectoryLogger;
import choreo.auto.AutoFactory;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

/**
 * Runs an auto in simulation and checks that the paths are followed, the event
 * markers fire, and the bumpers never hit a trench wall, a hub, or the field border.
 * <p>
 * {@code ./gradlew simAuto -Pauto="Left Fire First" -Pred=true}
 */
class AutoSimTest {
    private static final double BUMPER_HALF_WIDTH = 0.889 / 2;
    private static final double FIELD_LENGTH = 16.541;
    private static final double FIELD_WIDTH = 8.052;
    /** {center x, center y, size x, size y} for the trench walls, then the hubs. */
    private static final double[][] OBSTACLES = {
            {4.625, 1.432, 1.346, 0.305}, {4.625, 6.638, 1.346, 0.305},
            {11.915, 1.432, 1.346, 0.305}, {11.915, 6.638, 1.346, 0.305},
            {4.624, 4.035, 1.194, 1.194}, {11.917, 4.034, 1.194, 1.194}};

    private static final double MAX_TRACKING_ERROR_METERS = 0.15;
    private static final double MAX_FINAL_ERROR_METERS = 0.05;
    private static final double MAX_FINAL_ERROR_DEGREES = 3.0;

    private static final class Run {
        Trajectory<SwerveSample> trajectory;
        double startTime;
        Double endTime;
        double maxError;
        Pose2d endPose;
        Pose2d target;
    }

    @Test
    void runAuto() throws Exception {
        String auto = System.getProperty("auto", "Left Fire First");
        boolean red = Boolean.parseBoolean(System.getProperty("red", "false"));
        double seconds = Double.parseDouble(System.getProperty("seconds", "20"));

        SimHarness sim = new SimHarness(red);

        // Wraps the robot's trajectory logger to see when each trajectory starts and ends
        List<Run> runs = new ArrayList<>();
        AutoFactory factory = (AutoFactory) SimHarness.field(sim.container, RobotContainer.class, "autoFactory");
        @SuppressWarnings("unchecked")
        TrajectoryLogger<SwerveSample> robotLogger = (TrajectoryLogger<SwerveSample>) SimHarness.field(factory,
                AutoFactory.class, "trajectoryLogger");
        TrajectoryLogger<SwerveSample> testLogger = (trajectory, starting) -> {
            robotLogger.accept(trajectory, starting);
            double now = Timer.getFPGATimestamp();
            if (starting) {
                Run run = new Run();
                run.trajectory = trajectory;
                run.startTime = now;
                runs.add(run);
                System.out.printf("[%6.2f] trajectory %s started at %s (%.2f s long)%n", now, trajectory.name(),
                        SimHarness.format(sim.drivebase.getPose()), trajectory.getTotalTime());
            } else {
                Run run = runs.get(runs.size() - 1);
                run.endTime = now;
                run.endPose = sim.drivebase.getPose();
                run.target = trajectory.getFinalPose(red).orElseThrow();
                System.out.printf("[%6.2f] trajectory %s ended at %s, target %s, max tracking error %.3f m%n",
                        now, trajectory.name(), SimHarness.format(run.endPose), SimHarness.format(run.target),
                        run.maxError);
            }
        };
        SimHarness.setField(factory, AutoFactory.class, "trajectoryLogger", testLogger);

        List<String> events = new ArrayList<>();
        CommandScheduler.getInstance().onCommandInitialize(command -> {
            if (!runs.isEmpty()) {
                events.add(command.getName());
                System.out.printf("[%6.2f]   started %s at %s%n", Timer.getFPGATimestamp(), command.getName(),
                        SimHarness.format(sim.drivebase.getPose()));
            }
        });

        // Let the dashboard settle, then pick the auto while disabled
        sim.step(25);
        sim.selectAuto(auto);
        sim.step(10);
        System.out.printf("Running \"%s\" on %s from %s%n", auto, red ? "red" : "blue",
                SimHarness.format(sim.drivebase.getPose()));

        sim.setMode(true, true);
        double minClearance = Double.MAX_VALUE;
        Pose2d minClearancePose = sim.drivebase.getPose();
        double maxEstimateError = 0;
        Pose2d lastTrajectoryEndTruth = null;
        int loops = (int) Math.round(seconds / SimHarness.LOOP_SECONDS);
        for (int i = 0; i < loops; i++) {
            sim.step(1);
            Pose2d truePose = sim.drivebase.getSimPose();
            // Vision should keep the estimate on the robot's actual pose
            maxEstimateError = Math.max(maxEstimateError,
                    truePose.getTranslation().getDistance(sim.drivebase.getPose().getTranslation()));
            if (runs.size() == 2 && runs.get(1).endTime != null && lastTrajectoryEndTruth == null) {
                lastTrajectoryEndTruth = truePose;
            }
            double clearance = clearance(truePose);
            if (clearance < minClearance) {
                minClearance = clearance;
                minClearancePose = truePose;
            }
            if (!runs.isEmpty()) {
                Run run = runs.get(runs.size() - 1);
                if (run.endTime == null) {
                    double t = Timer.getFPGATimestamp() - run.startTime;
                    Optional<SwerveSample> sample = run.trajectory.sampleAt(t, red);
                    if (sample.isPresent()) {
                        double error = sim.drivebase.getPose().getTranslation()
                                .getDistance(sample.get().getPose().getTranslation());
                        run.maxError = Math.max(run.maxError, error);
                    }
                }
            }
            if (i % 25 == 0) {
                System.out.printf("  t=%5.2f pose %s%n", i * SimHarness.LOOP_SECONDS,
                        SimHarness.format(sim.drivebase.getPose()));
            }
        }
        Pose2d autoEndTruth = sim.drivebase.getSimPose();
        sim.setMode(false, true);
        sim.step(2);

        System.out.printf("Ended at %s; closest to a wall or hub: %.3f m at %s%n",
                SimHarness.format(sim.drivebase.getPose()), minClearance, SimHarness.format(minClearancePose));
        System.out.println("Commands started during auto: " + events);
        System.out.printf("Pose estimate vs. true pose: at most %.3f m apart%n", maxEstimateError);

        assertEquals(2, runs.size(), "Both trajectories should start");
        for (Run run : runs) {
            String name = run.trajectory.name();
            assertTrue(run.endTime != null, name + " should finish");
            assertTrue(run.endTime - run.startTime >= run.trajectory.getTotalTime() - 0.05,
                    name + " should run its full length, not get cut short");
            assertTrue(run.maxError <= MAX_TRACKING_ERROR_METERS,
                    String.format("%s strayed %.3f m from the path", name, run.maxError));
            double finalError = run.endPose.getTranslation().getDistance(run.target.getTranslation());
            double finalHeadingError = Math.abs(run.endPose.getRotation().minus(run.target.getRotation()).getDegrees());
            assertTrue(finalError <= MAX_FINAL_ERROR_METERS,
                    String.format("%s ended %.3f m from its target", name, finalError));
            assertTrue(finalHeadingError <= MAX_FINAL_ERROR_DEGREES,
                    String.format("%s ended %.1f° from its target heading", name, finalHeadingError));
        }
        assertTrue(lastTrajectoryEndTruth != null, "The last trajectory should finish before auto ends");
        double creep = lastTrajectoryEndTruth.getTranslation().getDistance(autoEndTruth.getTranslation());
        System.out.printf("Moved %.3f m while shooting after the last trajectory%n", creep);
        assertTrue(creep < 0.02, String.format("Robot crept %.3f m after the last trajectory", creep));
        assertTrue(maxEstimateError < 0.05,
                String.format("Pose estimate drifted %.3f m from the true pose", maxEstimateError));
        assertTrue(events.contains("IntakeGamePiece"), "The IntakeGamePiece marker should fire");
        assertTrue(events.contains("StopIntake"), "The StopIntake marker should fire");
        assertTrue(minClearance >= 0, "Bumpers hit something at " + SimHarness.format(minClearancePose));
    }

    /** Smallest gap between the bumpers and anything on the field, negative if they overlap. */
    static double clearance(Pose2d pose) {
        double min = Double.MAX_VALUE;
        double cos = pose.getRotation().getCos();
        double sin = pose.getRotation().getSin();
        int samplesPerSide = 24;
        for (int k = 0; k < 4 * samplesPerSide; k++) {
            int side = k / samplesPerSide;
            double along = -BUMPER_HALF_WIDTH + 2 * BUMPER_HALF_WIDTH * (k % samplesPerSide) / samplesPerSide;
            double localX = side == 0 ? BUMPER_HALF_WIDTH : side == 1 ? -BUMPER_HALF_WIDTH : along;
            double localY = side == 2 ? BUMPER_HALF_WIDTH : side == 3 ? -BUMPER_HALF_WIDTH : along;
            double x = pose.getX() + localX * cos - localY * sin;
            double y = pose.getY() + localX * sin + localY * cos;
            min = Math.min(min, Math.min(Math.min(x, FIELD_LENGTH - x), Math.min(y, FIELD_WIDTH - y)));
            for (double[] box : OBSTACLES) {
                min = Math.min(min, boxDistance(x - box[0], y - box[1], box[2] / 2, box[3] / 2));
            }
        }
        // Obstacle corners can poke into a bumper side between samples
        for (double[] box : OBSTACLES) {
            for (int sx = -1; sx <= 1; sx += 2) {
                for (int sy = -1; sy <= 1; sy += 2) {
                    double dx = box[0] + sx * box[2] / 2 - pose.getX();
                    double dy = box[1] + sy * box[3] / 2 - pose.getY();
                    min = Math.min(min, boxDistance(dx * cos + dy * sin, -dx * sin + dy * cos,
                            BUMPER_HALF_WIDTH, BUMPER_HALF_WIDTH));
                }
            }
        }
        return min;
    }

    /** Distance from a point to a box centered on the origin, negative inside it. */
    private static double boxDistance(double dx, double dy, double halfX, double halfY) {
        double outsideX = Math.abs(dx) - halfX;
        double outsideY = Math.abs(dy) - halfY;
        if (outsideX > 0 || outsideY > 0) {
            return Math.hypot(Math.max(outsideX, 0), Math.max(outsideY, 0));
        }
        return Math.max(outsideX, outsideY);
    }
}
