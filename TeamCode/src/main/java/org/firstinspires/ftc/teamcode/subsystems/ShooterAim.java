package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/*
 * Aims the rotating shooter at the hive, using the robot's field position and heading.
 *
 * Usage:
 *   init():  ShooterAim.configure(turretServo);
 *   loop():  turretServo.setPosition(ShooterAim.servoPosition(x, y, heading));
 *
 * x and y are in field inches and heading is in radians, straight from follower.pose().
 * The robot's pose must be in the same field coordinates as HIVE_X / HIVE_Y.
 */
public final class ShooterAim {

    // Where the hive is on the field (inches).
    public static final double HIVE_X = 72.0;
    public static final double HIVE_Y = 72.0;

    // 5-turn servo: 1800 degrees of travel across servo positions 0.0 to 1.0.
    public static final double SERVO_RANGE_DEG = 1800.0;

    // 30-tooth gear on the servo drives a 180-tooth gear on the shooter (6:1),
    // so the shooter gets 1800 / 6 = 300 degrees of travel.
    public static final double SERVO_GEAR_TEETH = 30.0;
    public static final double SHOOTER_GEAR_TEETH = 180.0;

    // Servo position where the shooter points straight forward with the robot.
    // At 0.5 the shooter can turn 150 degrees each way.
    public static final double NEUTRAL_POSITION = 0.5;

    // Set to true if the shooter turns away from the hive instead of toward it.
    public static final boolean REVERSED = false;

    private ShooterAim() {}

    /**
     * Call once in init(). The hub sends 600-2400 us by default, but the servo needs
     * 500-2500 us for its full 1800 degrees. Without this, every angle comes out ~10% short.
     */
    public static void configure(Servo servo) {
        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
    }

    /**
     * Angle the shooter needs to turn, in degrees, relative to the front of the robot.
     * Positive = left (counter-clockwise), negative = right. Handy for telemetry.
     */
    public static double angleToHive(double robotX, double robotY, double robotHeading) {
        // Direction from the robot to the hive on the field.
        double fieldAngle = Math.atan2(HIVE_Y - robotY, HIVE_X - robotX);
        // Subtract the robot's heading to get the angle relative to the robot.
        return Math.toDegrees(normalizeAngle(fieldAngle - robotHeading));
    }

    /** Servo position (0.0 to 1.0) that points the shooter at the hive. */
    public static double servoPosition(double robotX, double robotY, double robotHeading) {
        return positionForAngle(angleToHive(robotX, robotY, robotHeading));
    }

    /**
     * Servo position (0.0 to 1.0) for a shooter angle in degrees relative to the robot.
     * 0 = straight forward, positive = left. Used by the bench test to command exact angles.
     */
    public static double positionForAngle(double shooterDeg) {
        // The servo has to turn 6x as far as the shooter because of the gears.
        double servoDeg = shooterDeg * SHOOTER_GEAR_TEETH / SERVO_GEAR_TEETH;
        if (REVERSED) {
            servoDeg = -servoDeg;
        }

        // Offset from the forward position, then clip to the servo's limits.
        // If the hive is in the blind spot behind the robot, the shooter stops at its limit.
        return Range.clip(NEUTRAL_POSITION + servoDeg / SERVO_RANGE_DEG, 0.0, 1.0);
    }

    /** Wraps an angle into the range -PI to PI radians. */
    private static double normalizeAngle(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }
}