package frc.robot.constants;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.units.measure.Voltage;

/**
 * Most of these come from Tuner X's Swerve Project Generator. The robot code
 * won't start on the real robot until the gear ratios are filled in.
 */
public final class SwerveConstants {
    /** "" for the roboRIO bus, otherwise the CANivore's name. */
    public static final String CAN_BUS = ""; // TODO
    public static final int PIGEON_ID = 0; // TODO

    /** Free speed at 12 V, also used as the teleop top speed. */
    public static final LinearVelocity MAX_SPEED = MetersPerSecond.of(0.0); // TODO

    public static final class Drive {
        public static final double kP = 0.0; // TODO
        public static final double kI = 0.0; // TODO
        public static final double kD = 0.0; // TODO
        public static final double kS = 0.0; // TODO
        public static final double kV = 0.0; // TODO

        public static final double GEAR_RATIO = 0.0; // TODO
        /** Drive motor turns for each full turn of the steer motor. */
        public static final double COUPLE_RATIO = 0.0; // TODO
        public static final Distance WHEEL_RADIUS = Inches.of(0.0); // TODO
        /** Stator current where the wheels start to slip. */
        public static final Current SLIP_CURRENT = Amps.of(0.0); // TODO

        public static final boolean LEFT_INVERTED = false; // TODO
        public static final boolean RIGHT_INVERTED = false; // TODO
    }

    public static final class Steer {
        public static final double kP = 0.0; // TODO
        public static final double kI = 0.0; // TODO
        public static final double kD = 0.0; // TODO
        public static final double kS = 0.0; // TODO
        public static final double kV = 0.0; // TODO
        public static final double kA = 0.0; // TODO

        public static final double GEAR_RATIO = 0.0; // TODO
        public static final Current CURRENT_LIMIT = Amps.of(0.0); // TODO
    }

    /** Holds the robot's heading while aiming the shooter at the hub (hold B). */
    public static final class Aim {
        public static final double kP = 0.0; // TODO
        public static final double kI = 0.0; // TODO
        public static final double kD = 0.0; // TODO
    }

    // Module positions are from the robot center, +X forward and +Y left
    public static final class FrontLeft {
        public static final int DRIVE_MOTOR_ID = 0; // TODO
        public static final int STEER_MOTOR_ID = 0; // TODO
        public static final int ENCODER_ID = 0; // TODO
        public static final Angle ENCODER_OFFSET = Rotations.of(0.0); // TODO
        public static final boolean STEER_INVERTED = false; // TODO
        public static final boolean ENCODER_INVERTED = false; // TODO
        public static final Distance X = Inches.of(0.0); // TODO
        public static final Distance Y = Inches.of(0.0); // TODO
    }

    public static final class FrontRight {
        public static final int DRIVE_MOTOR_ID = 0; // TODO
        public static final int STEER_MOTOR_ID = 0; // TODO
        public static final int ENCODER_ID = 0; // TODO
        public static final Angle ENCODER_OFFSET = Rotations.of(0.0); // TODO
        public static final boolean STEER_INVERTED = false; // TODO
        public static final boolean ENCODER_INVERTED = false; // TODO
        public static final Distance X = Inches.of(0.0); // TODO
        public static final Distance Y = Inches.of(0.0); // TODO
    }

    public static final class BackLeft {
        public static final int DRIVE_MOTOR_ID = 0; // TODO
        public static final int STEER_MOTOR_ID = 0; // TODO
        public static final int ENCODER_ID = 0; // TODO
        public static final Angle ENCODER_OFFSET = Rotations.of(0.0); // TODO
        public static final boolean STEER_INVERTED = false; // TODO
        public static final boolean ENCODER_INVERTED = false; // TODO
        public static final Distance X = Inches.of(0.0); // TODO
        public static final Distance Y = Inches.of(0.0); // TODO
    }

    public static final class BackRight {
        public static final int DRIVE_MOTOR_ID = 0; // TODO
        public static final int STEER_MOTOR_ID = 0; // TODO
        public static final int ENCODER_ID = 0; // TODO
        public static final Angle ENCODER_OFFSET = Rotations.of(0.0); // TODO
        public static final boolean STEER_INVERTED = false; // TODO
        public static final boolean ENCODER_INVERTED = false; // TODO
        public static final Distance X = Inches.of(0.0); // TODO
        public static final Distance Y = Inches.of(0.0); // TODO
    }

    /**
     * Stand-ins so the drivetrain works in simulation, roughly an SDS MK4i L2
     * on a 27.5 in frame. Not measured from our robot.
     */
    public static final class Sim {
        public static final int PIGEON_ID = 40;
        public static final LinearVelocity MAX_SPEED = MetersPerSecond.of(4.70);

        public static final double DRIVE_kP = 0.1;
        public static final double DRIVE_kV = 0.124;
        /** MK4i L2: 50:14 * 17:27 * 45:15 */
        public static final double DRIVE_GEAR_RATIO = (50.0 / 14.0) * (17.0 / 27.0) * (45.0 / 15.0);
        public static final double COUPLE_RATIO = 50.0 / 14.0;
        public static final Distance WHEEL_RADIUS = Inches.of(2.0);
        public static final Current SLIP_CURRENT = Amps.of(120.0);

        public static final double STEER_kP = 100.0;
        public static final double STEER_kD = 0.5;
        public static final double STEER_kS = 0.1;
        public static final double STEER_kV = 2.66;
        public static final double STEER_GEAR_RATIO = 150.0 / 7.0;
        public static final Current STEER_CURRENT_LIMIT = Amps.of(60.0);

        public static final double AIM_kP = 6.0;

        /** From the robot center to each module, in both X and Y. */
        public static final Distance MODULE_OFFSET = Inches.of(10.875);
        // Front left, front right, back left, back right. 21+ so they don't
        // collide with the mechanism motors
        public static final int[] DRIVE_MOTOR_IDS = { 21, 23, 25, 27 };
        public static final int[] STEER_MOTOR_IDS = { 22, 24, 26, 28 };
        public static final int[] ENCODER_IDS = { 21, 23, 25, 27 };

        public static final MomentOfInertia STEER_INERTIA = KilogramSquareMeters.of(0.01);
        public static final MomentOfInertia DRIVE_INERTIA = KilogramSquareMeters.of(0.01);
        public static final Voltage STEER_FRICTION_VOLTAGE = Volts.of(0.2);
        public static final Voltage DRIVE_FRICTION_VOLTAGE = Volts.of(0.2);
    }
}
