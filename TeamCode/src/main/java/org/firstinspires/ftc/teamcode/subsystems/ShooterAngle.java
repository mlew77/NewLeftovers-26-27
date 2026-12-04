package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/*
 * The hood: two goBILDA 300-degree servos, "hood1" and "hood2", mounted facing each other.
 *
 * Usage:
 *   init():  hood = new ShooterAngle(hardwareMap);
 *   loop():  hood.setPosition(ShotTable.hoodPosition(distance));   // or hood.setAngle(degrees)
 *
 * Position is the servo position (0.0 to 1.0), which is what ShotTable stores.
 * Angle is the same thing in degrees of servo travel (0 to 300), easier to step through in Shooter Test.
 */
public class ShooterAngle {

    /** Degrees the servos turn from position 0.0 to 1.0 (goBILDA dual mode servo). */
    public static final double SERVO_RANGE_DEG = 300.0;

    // Mounted facing each other, so hood2 has to turn the opposite way.
    // Check this with the hood linkage disconnected before running both together.
    private static final boolean HOOD2_REVERSED = true;

    // Keep the hood inside what the linkage can reach. Narrow these once you know where it binds.
    public static final double MIN_POSITION = 0.0;
    public static final double MAX_POSITION = 1.0;

    /** Where the hood goes when teleop starts. */
    public static final double STOW_POSITION = 0.0;

    private final Servo hood1;
    private final Servo hood2;
    private double position = STOW_POSITION;   // last position sent to the servos

    public ShooterAngle(HardwareMap hardwareMap) {
        hood1 = hardwareMap.get(Servo.class, "hood1");
        hood2 = hardwareMap.get(Servo.class, "hood2");

        if (HOOD2_REVERSED) {
            hood2.setDirection(Servo.Direction.REVERSE);
        }

        // goBILDA 300-degree servos need 500-2500 us for their full range.
        // The hub defaults to 600-2400 us, which only gives ~270 degrees.
        setFullRange(hood1);
        setFullRange(hood2);
    }

    /** Servo position, 0.0 to 1.0 (what ShotTable stores). Clipped to MIN_POSITION..MAX_POSITION. */
    public void setPosition(double newPosition) {
        position = Range.clip(newPosition, MIN_POSITION, MAX_POSITION);
        hood1.setPosition(position);
        hood2.setPosition(position);   // hood2 is mirrored by its direction setting
    }

    /** Same as setPosition, in degrees of servo travel (0 to 300). */
    public void setAngle(double degrees) {
        setPosition(degrees / SERVO_RANGE_DEG);
    }

    public void stow() {
        setPosition(STOW_POSITION);
    }

    public double getPosition() {
        return position;
    }

    public double getAngle() {
        return position * SERVO_RANGE_DEG;
    }

    public void addTelemetry(Telemetry t) {
        t.addData("Hood position", "%.3f", position);
        t.addData("Hood angle (deg)", "%.0f", getAngle());
    }

    /** Widens a servo's signal to 500-2500 us so 0.0-1.0 covers its full rated range. */
    private static void setFullRange(Servo servo) {
        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
    }
}
