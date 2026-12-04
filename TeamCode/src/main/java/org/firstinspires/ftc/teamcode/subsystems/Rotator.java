package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/*
 * Turns the shooter with a 5-turn servo.
 *
 * A 30-tooth gear on the servo drives a 180-tooth gear on the shooter (6:1), so the servo
 * turns 6x as far as the shooter. The servo can turn 3/2 pi each way from center before the
 * big gear hits its stop, so the shooter can turn (3/2 pi) / 6 = pi/4 (45 degrees) each way.
 *
 * Angles are in radians from the front of the robot: 0 = straight forward, positive = left.
 *
 * Usage:
 *   init():  rotator = new Rotator(hardwareMap);
 *   loop():  rotator.aimAt(follower.pose(), hiveX, hiveY);   // or rotator.center()
 *            only feed balls while rotator.isOnTarget() is true
 */
public class Rotator {

    // 5-turn servo: 1800 degrees (10 pi radians) of travel across positions 0.0 to 1.0.
    private static final double SERVO_RANGE = 10 * Math.PI;

    // 30-tooth gear on the servo drives a 180-tooth gear on the shooter.
    private static final double GEAR_RATIO = 180.0 / 30.0;

    // How far the servo can turn each way from center before the big gear hits its stop.
    private static final double SERVO_LIMIT = 1.5 * Math.PI;

    // Stay this far short of the stop (measured at the servo) so the servo doesn't stall against it.
    // 15 degrees at the servo is 2.5 degrees at the shooter. Set to 0 to use the full 45 degrees.
    private static final double SERVO_LIMIT_MARGIN = Math.toRadians(15);

    // Check these on the robot with the Shooter Bench Test.
    private static final double CENTER_POSITION = 0.5;   // servo position where the shooter faces straight forward
    private static final boolean REVERSED = false;       // set true if positive angles turn the shooter right

    /** Farthest the shooter can turn each way from forward, in radians (42.5 degrees). */
    public static final double MAX_ANGLE = (SERVO_LIMIT - SERVO_LIMIT_MARGIN) / GEAR_RATIO;

    private final Servo rotator;
    private double targetAngle = 0.0;   // angle last asked for, before clipping (radians)
    private boolean onTarget = true;

    public Rotator(HardwareMap hardwareMap) {
        rotator = hardwareMap.get(Servo.class, "pivot");   // name in the robot configuration

        // The hub sends 600-2400 us by default, but the servo needs 500-2500 us for its
        // full 1800 degrees. Without this, every angle comes out ~10% short.
        if (rotator instanceof PwmControl) {
            ((PwmControl) rotator).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
    }

    /** Points the shooter at an angle from the robot's front, in radians (positive = left). */
    public void setAngle(double radians) {
        targetAngle = normalizeAngle(radians);
        onTarget = Math.abs(targetAngle) <= MAX_ANGLE;

        // Past the stops, hold at the limit. isOnTarget() tells the caller not to feed.
        double angle = Range.clip(targetAngle, -MAX_ANGLE, MAX_ANGLE);

        // The servo has to turn 6x as far as the shooter because of the gears.
        double servoAngle = angle * GEAR_RATIO;
        if (REVERSED) {
            servoAngle = -servoAngle;
        }
        rotator.setPosition(CENTER_POSITION + servoAngle / SERVO_RANGE);
    }

    /** Points the shooter at a spot on the field in inches, like the hive. */
    public void aimAt(Pose robotPose, double targetX, double targetY) {
        setAngle(angleTo(robotPose, targetX, targetY));
    }

    /** Points the shooter straight forward. */
    public void center() {
        setAngle(0.0);
    }

    /** False when the target is past the stops. Don't feed; the driver turns the robot. */
    public boolean isOnTarget() { return onTarget; }

    /**
     * Angle from the robot's front to a spot on the field, in radians (positive = left).
     * The pose must be in the same field coordinates as targetX / targetY.
     */
    public static double angleTo(Pose robotPose, double targetX, double targetY) {
        double fieldAngle = Math.atan2(targetY - robotPose.y(), targetX - robotPose.x());
        return normalizeAngle(fieldAngle - robotPose.heading());
    }

    public void addTelemetry(Telemetry t) {
        t.addData("Rotator target (deg)", "%.1f", Math.toDegrees(targetAngle));
        t.addData("Rotator position", "%.4f", rotator.getPosition());
        t.addData("Rotator on target", onTarget);
    }

    /** Wraps an angle into the range -PI to PI radians. */
    private static double normalizeAngle(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }
}
