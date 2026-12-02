package frc.robot.constants;

import static edu.wpi.first.units.Units.RotationsPerSecond;

import edu.wpi.first.units.measure.AngularVelocity;

public final class OperatorConstants {
    public static final int kDriverControllerPort = 0;
    public static final int kOperatorControllerPort = 1;
    public static final double DEADBAND = 0.01;
    /** Fraction of top speed the left stick can reach. */
    public static final double TRANSLATION_SCALE = 0.8;
    public static final AngularVelocity MAX_ANGULAR_SPEED = RotationsPerSecond.of(0.75); // TODO: tune with the driver
}
