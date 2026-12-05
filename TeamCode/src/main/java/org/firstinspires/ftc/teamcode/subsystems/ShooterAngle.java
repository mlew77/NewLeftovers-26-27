package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/*
 * The hood: one goBILDA 300-degree servo, "shootangle". The hood itself only tilts about 90 degrees.
 *
 *   Angle    = degrees the hood is tilted up from zero (0 = all the way down, on its stop).
 *   Position = raw servo position, 0.0 to 1.0. This is what ShotTable stores.
 *
 * A servo can't tell the code where it actually is: it only knows the last position it was sent.
 * So telemetry shows where the hood was TOLD to go. If the hood is jammed or the servo is
 * unplugged, telemetry still shows the commanded angle.
 *
 * Set ZERO_POSITION, REVERSED and MAX_ANGLE on the robot with the Shooter Angle Test.
 *
 * Usage:
 *   init():  hood = new ShooterAngle(hardwareMap);
 *   start(): hood.zero();                                          // the servo is limp until the first move
 *   loop():  hood.setPosition(ShotTable.hoodPosition(distance));   // or hood.setAngle(degrees)
 *            hood.addTelemetry(telemetry);
 */
public class ShooterAngle {

    /** Degrees the servo turns from position 0.0 to 1.0 (goBILDA dual mode servo). */
    public static final double SERVO_RANGE_DEG = 300.0;

    // Servo position with the hood all the way down, resting on its stop. zero() goes here and
    // angles are measured from here. PLACEHOLDER: find it with the Shooter Angle Test.
    // 0.05 is where BetterTeleOp parks the hood (its position 0.0, with the hub's default 600-2400 us range).
    private static final double ZERO_POSITION = 0.05;

    // Set true if a bigger position tilts the hood down instead of up.
    private static final boolean REVERSED = false;

    /** Farthest the hood can tilt up from zero, in degrees. A few short of the ~90 degree stop so the servo doesn't stall on it. */
    public static final double MAX_ANGLE = 85;

    private final Servo shootAngle;

    private double zeroPosition = ZERO_POSITION;   // only changes if the Shooter Angle Test nudges it
    private double targetAngle = 0.0;              // angle last asked for, before clipping (degrees)
    private double angle = 0.0;                    // angle sent to the servo (degrees)
    private double position = ZERO_POSITION;       // servo position sent to the servo
    private boolean positionSent = false;          // the servo is limp until it's sent a position

    public ShooterAngle(HardwareMap hardwareMap) {
        shootAngle = hardwareMap.get(Servo.class, "shootangle");   // name in the robot configuration

        // goBILDA 300-degree servos need 500-2500 us for their full range.
        // The hub defaults to 600-2400 us, which only gives ~270 degrees.
        if (shootAngle instanceof PwmControl) {
            ((PwmControl) shootAngle).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
    }

    /** Tilts the hood to an angle above zero, in degrees. Held between 0 and MAX_ANGLE. */
    public void setAngle(double degrees) {
        targetAngle = degrees;
        angle = Range.clip(degrees, 0.0, MAX_ANGLE);

        double offset = angle / SERVO_RANGE_DEG;
        position = REVERSED ? zeroPosition - offset : zeroPosition + offset;
        shootAngle.setPosition(position);
        positionSent = true;
    }

    /** Moves the hood to a raw servo position (what ShotTable stores). Held inside the same limits as setAngle. */
    public void setPosition(double newPosition) {
        double degrees = (newPosition - zeroPosition) * SERVO_RANGE_DEG;
        setAngle(REVERSED ? -degrees : degrees);
    }

    /** Moves the hood all the way down, to 0 degrees. */
    public void zero() {
        setAngle(0.0);
    }

    /**
     * Shooter Angle Test only: moves zero by this many degrees (positive = up), and the hood
     * with it. When the hood rests right on its stop at 0 degrees, copy getZeroPosition()
     * into ZERO_POSITION.
     */
    public void nudgeZero(double degrees) {
        double offset = degrees / SERVO_RANGE_DEG;
        zeroPosition = Range.clip(REVERSED ? zeroPosition - offset : zeroPosition + offset, 0.0, 1.0);
        setAngle(targetAngle);   // resend so the hood follows the new zero
    }

    /** Angle the hood was last sent to, in degrees above zero. */
    public double getAngle() {
        return angle;
    }

    /** Servo position last sent, 0.0 to 1.0. */
    public double getPosition() {
        return position;
    }

    /** Servo position of 0 degrees right now (ZERO_POSITION, unless nudgeZero() moved it). */
    public double getZeroPosition() {
        return zeroPosition;
    }

    public void addTelemetry(Telemetry t) {
        if (!positionSent) {
            t.addData("Hood", "not set yet (the servo is limp until zero() or setAngle())");
            return;
        }
        t.addData("Hood angle (deg)", "%.1f", angle);
        t.addData("Hood position", "%.3f", position);
        if (targetAngle != angle) {
            t.addData("Hood limited", "asked for %.1f deg, range is 0 to %.0f", targetAngle, MAX_ANGLE);
        }
    }
}
