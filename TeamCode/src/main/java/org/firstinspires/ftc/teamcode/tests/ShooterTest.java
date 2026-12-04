package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.Rotator;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.ShooterAngle;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/*
 * Bench test for the shooter parts, using the same subsystems as teleop:
 * flywheel (Shooter), hood (ShooterAngle) and turret (Rotator).
 *
 * Filling in ShotTable: put the robot a measured distance from the hive (tape measure from the
 * robot's center to the hive point), change speed and hood until shots go in, then copy
 * "Speed setting" and "Hood position" from telemetry into a ShotTable row for that distance.
 *
 * Checks for Rotator: at 0 degrees the shooter should point straight forward (if not, adjust
 * CENTER_POSITION), and D-pad left should turn it left (if not, set REVERSED to true).
 *
 * Controls (gamepad 1)
 *   Y ................... flywheel on / off
 *   Right / left bumper . flywheel speed +/- 50 ticks/s
 *   D-pad up / down ..... hood +/- 5 degrees
 *   D-pad left / right .. turret left / right 5 degrees
 *   A ................... turret back to straight forward (0 degrees)
 *   Right trigger (hold)  run the transfer to feed a ball (only if "transfer" is in the config)
 */
@TeleOp(name = "Shooter Test", group = "Test")
public class ShooterTest extends OpMode {

    // ---------------- Tuning ----------------
    private static final double VELOCITY_STEP = 50;      // ticks per second
    private static final double MAX_VELOCITY = 2800;     // about the fastest a 6000 rpm motor (28 ticks/rev) spins
    private static final double HOOD_STEP_DEG = 5;
    private static final double TURRET_STEP_DEG = 5;

    // ---------------- Subsystems ----------------
    private Shooter shooter;
    private ShooterAngle hood;
    private Rotator rotator;
    private Transfer transfer;   // null if there's no "transfer" motor in the config

    // ---------------- State ----------------
    private boolean shooterOn = false;
    private double targetVelocity = 1200;   // ticks/s, starts at ShotTable's first row
    private double hoodAngle = 0.0;         // degrees of hood servo travel
    private double turretAngle = 0.0;       // degrees, 0 = forward, positive = left

    @Override
    public void init() {
        shooter = new Shooter(hardwareMap);
        hood = new ShooterAngle(hardwareMap);
        rotator = new Rotator(hardwareMap);

        // The feed is optional, so this still runs with the shooter on its own.
        if (hardwareMap.tryGet(DcMotorEx.class, "transfer") != null) {
            transfer = new Transfer(hardwareMap);
        }
    }

    @Override
    public void start() {
        // Throw away button presses from before start, so the flywheel doesn't switch on by itself.
        gamepad1.yWasPressed();
        gamepad1.rightBumperWasPressed();
        gamepad1.leftBumperWasPressed();
        gamepad1.dpadUpWasPressed();
        gamepad1.dpadDownWasPressed();
        gamepad1.dpadLeftWasPressed();
        gamepad1.dpadRightWasPressed();
        gamepad1.aWasPressed();
    }

    @Override
    public void loop() {
        updateShooter();
        updateHood();
        updateTurret();
        updateFeed();
    }

    // ---------------- Flywheel ----------------

    private void updateShooter() {
        if (gamepad1.yWasPressed()) {
            shooterOn = !shooterOn;
        }
        if (gamepad1.rightBumperWasPressed()) {
            targetVelocity += VELOCITY_STEP;
        }
        if (gamepad1.leftBumperWasPressed()) {
            targetVelocity -= VELOCITY_STEP;
        }
        targetVelocity = Range.clip(targetVelocity, 0.0, MAX_VELOCITY);

        // Speed can be changed while off; it's only sent while the flywheel is on.
        if (shooterOn) {
            shooter.shoot(targetVelocity);
        } else {
            shooter.stop();
        }

        telemetry.addData("Flywheel", shooterOn ? "ON" : "off");
        telemetry.addData("Speed setting (ticks/s)", "%.0f", targetVelocity);
        shooter.addTelemetry(telemetry);
    }

    // ---------------- Hood ----------------

    private void updateHood() {
        if (gamepad1.dpadUpWasPressed()) {
            hoodAngle += HOOD_STEP_DEG;
        }
        if (gamepad1.dpadDownWasPressed()) {
            hoodAngle -= HOOD_STEP_DEG;
        }

        // ShooterAngle clips to its limits; read the angle back so this stays inside them too.
        hood.setAngle(hoodAngle);
        hoodAngle = hood.getAngle();

        hood.addTelemetry(telemetry);
    }

    // ---------------- Turret ----------------

    private void updateTurret() {
        if (gamepad1.dpadLeftWasPressed()) {
            turretAngle += TURRET_STEP_DEG;
        }
        if (gamepad1.dpadRightWasPressed()) {
            turretAngle -= TURRET_STEP_DEG;
        }
        if (gamepad1.aWasPressed()) {
            turretAngle = 0.0;
        }

        double limit = Math.toDegrees(Rotator.MAX_ANGLE);
        turretAngle = Range.clip(turretAngle, -limit, limit);

        // Same conversion teleop uses, so this checks the gear math and direction.
        rotator.setAngle(Math.toRadians(turretAngle));

        telemetry.addData("Turret angle (deg, + = left)", "%.1f", turretAngle);
        telemetry.addData("Turret limit (deg)", "+/- %.1f", limit);
        rotator.addTelemetry(telemetry);
    }

    // ---------------- Feed ----------------

    private void updateFeed() {
        if (transfer == null) {
            telemetry.addData("Feed", "no \"transfer\" motor in the config");
            return;
        }

        boolean feeding = gamepad1.right_trigger_pressed;
        if (feeding) {
            transfer.feed();
        } else {
            transfer.stop();
        }

        telemetry.addData("Feed", feeding ? "FEEDING" : "hold right trigger to feed");
    }
}