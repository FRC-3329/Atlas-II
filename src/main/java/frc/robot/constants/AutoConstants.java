package frc.robot.constants;

public final class AutoConstants {
    /** Off because the cameras localize the robot before the match. */
    public static final boolean RESET_ODOMETRY = false;

    // Choreo path following. These add a correction on top of the trajectory's
    // own speeds, so 0 still follows the path without feedback.
    public static final class Translation {
        public static final double kP = 0.0; // TODO
        public static final double kI = 0.0; // TODO
        public static final double kD = 0.0; // TODO
    }

    public static final class Rotation {
        public static final double kP = 0.0; // TODO
        public static final double kI = 0.0; // TODO
        public static final double kD = 0.0; // TODO
    }

    /** Stand-ins so paths can be followed in simulation. Not tuned on our robot. */
    public static final class Sim {
        public static final double TRANSLATION_kP = 10.0;
        public static final double ROTATION_kP = 7.0;
    }
}
