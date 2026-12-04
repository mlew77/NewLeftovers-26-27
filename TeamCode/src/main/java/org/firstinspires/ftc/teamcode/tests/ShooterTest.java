package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.ShooterAim;

/*
 * Bench test for the shooter on its own: two flywheel motors, two hood servos, and the pivot.
 *
 * Controls (gamepad 1)
 *   Y ................... shooter on / off
 *   Right / left bumper . shooter power +/- 0.05
 *   D-pad up / down ..... hood angle +/- 5 degrees
 *   D-pad left / right .. pivot left / right 5 degrees
 *   A ................... pivot back to straight forward (0 degrees)
 */
@TeleOp(name = "Shooter Test", group = "Test")
public class ShooterTest extends OpMode {

    // ---------------- Tuning ----------------
    private static final double POWER_STEP = 0.05;
    private static final double HOOD_STEP_DEG = 5;
    private static final double PIVOT_STEP_DEG = 5;

    private static final double HOOD_SERVO_RANGE = 300;      // goBILDA dual mode servo: degrees from 0.0 to 1.0

    // Hood servos mounted facing each other on opposite sides need to turn opposite ways.
    // Check this with the hood linkage disconnected before running both together.
    private static final boolean HOOD2_REVERSED = true;

    // Pivot limits: how far the shooter can turn each way from forward (300 degrees of total travel).
    private static final double PIVOT_TRAVEL_DEG = ShooterAim.SERVO_RANGE_DEG
            * ShooterAim.SERVO_GEAR_TEETH / ShooterAim.SHOOTER_GEAR_TEETH;
    private static final double PIVOT_MIN_DEG = -ShooterAim.NEUTRAL_POSITION * PIVOT_TRAVEL_DEG;
    private static final double PIVOT_MAX_DEG = (1.0 - ShooterAim.NEUTRAL_POSITION) * PIVOT_TRAVEL_DEG;

    // ---------------- Hardware ----------------
    private DcMotor shooter1;
    private DcMotor shooter2;
    private Servo hood1;
    private Servo hood2;
    private Servo pivot;

    // ---------------- State ----------------
    private boolean shooterOn = false;
    private double shooterPower = 0.3;   // starts at the BetterTeleOp shooting power
    private double hoodAngle = 0.0;      // degrees
    private double pivotAngle = 0.0;     // degrees, 0 = forward, positive = left

    @Override
    public void init() {
        shooter1 = hardwareMap.get(DcMotor.class, "shooter1");
        shooter2 = hardwareMap.get(DcMotor.class, "shooter2");
        hood1 = hardwareMap.get(Servo.class, "hood1");
        hood2 = hardwareMap.get(Servo.class, "hood2");
        pivot = hardwareMap.get(Servo.class, "pivot");

        shooter1.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter2.setDirection(DcMotorSimple.Direction.FORWARD);

        // No encoders on the shooter motors, so run on plain power.
        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        if (HOOD2_REVERSED) {
            hood2.setDirection(Servo.Direction.REVERSE);
        }

        // goBILDA 300-degree servos need 500-2500 us for their full range.
        // The hub defaults to 600-2400 us, which only gives ~270 degrees.
        setFullRange(hood1);
        setFullRange(hood2);

        // Give the 5-turn pivot servo its full range of travel.
        ShooterAim.configure(pivot);
    }

    @Override
    public void loop() {
        updateShooter();
        updateHood();
        updatePivot();
    }

    // ---------------- Flywheel ----------------

    private void updateShooter() {
        if (gamepad1.yWasPressed()) {
            shooterOn = !shooterOn;
        }
        if (gamepad1.rightBumperWasPressed()) {
            shooterPower += POWER_STEP;
        }
        if (gamepad1.leftBumperWasPressed()) {
            shooterPower -= POWER_STEP;
        }
        shooterPower = Range.clip(shooterPower, 0.0, 1.0);

        // Power can be adjusted while off; it's only applied while the shooter is on.
        double applied = shooterOn ? shooterPower : 0.0;
        shooter1.setPower(applied);
        shooter2.setPower(applied);

        telemetry.addData("Shooter", shooterOn ? "ON" : "off");
        telemetry.addData("Shooter Power (set)", "%.2f", shooterPower);
    }

    // ---------------- Hood ----------------

    private void updateHood() {
        if (gamepad1.dpadUpWasPressed()) {
            hoodAngle += HOOD_STEP_DEG;
        }
        if (gamepad1.dpadDownWasPressed()) {
            hoodAngle -= HOOD_STEP_DEG;
        }
        hoodAngle = Range.clip(hoodAngle, 0.0, HOOD_SERVO_RANGE);

        // Both hood servos get the same position (hood2 is mirrored by its direction setting).
        double position = hoodAngle / HOOD_SERVO_RANGE;
        hood1.setPosition(position);
        hood2.setPosition(position);

        telemetry.addData("Hood Angle (deg)", hoodAngle);
        telemetry.addData("Hood Servo Position", "%.3f", position);
    }

    // ---------------- Pivot ----------------

    private void updatePivot() {
        if (gamepad1.dpadLeftWasPressed()) {
            pivotAngle += PIVOT_STEP_DEG;
        }
        if (gamepad1.dpadRightWasPressed()) {
            pivotAngle -= PIVOT_STEP_DEG;
        }
        if (gamepad1.aWasPressed()) {
            pivotAngle = 0.0;
        }
        pivotAngle = Range.clip(pivotAngle, PIVOT_MIN_DEG, PIVOT_MAX_DEG);

        // Same conversion the real aiming code uses, so this checks the gear math and direction.
        double position = ShooterAim.positionForAngle(pivotAngle);
        pivot.setPosition(position);

        telemetry.addData("Pivot Angle (deg, + = left)", pivotAngle);
        telemetry.addData("Pivot Servo Position", "%.4f", position);
    }

    // ---------------- Helpers ----------------

    /** Widens a servo's signal to 500-2500 us so 0.0-1.0 covers its full rated range. */
    private static void setFullRange(Servo servo) {
        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
    }
}