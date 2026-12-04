package org.firstinspires.ftc.teamcode.testopmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/*
 * Bench test for the flywheels (Shooter) on their own.
 *
 * Checks:
 *   1. Both wheels should spin the way that throws a ball out. If one is backward, flip its
 *      direction in Shooter.
 *   2. Both velocities should climb to the speed setting. If one stays near 0 while its wheel
 *      spins, that motor's encoder cable isn't plugged in (Shooter needs both encoders).
 *   3. "Spin-up time" is how long the wheels took to get inside Shooter's speed tolerance.
 *      Set MAX_SPINUP_SECONDS in teleop a little above it. If it never gets there, the
 *      tolerance is too tight or the velocity PIDF needs tuning.
 *   4. Hold the right trigger to feed a ball (if "transfer" is in the config) and watch how far
 *      the speed drops and how quickly it comes back.
 *
 * Controls (gamepad 1)
 *   Y ................... flywheels on / off
 *   Right / left bumper . speed +/- 50 ticks/s
 *   D-pad up / down ..... speed +/- 250 ticks/s
 *   Right trigger (hold)  feed with the transfer
 */
@TeleOp(name = "Flywheel Test", group = "Test")
public class FlywheelTest extends OpMode {

    private static final double FINE_STEP = 50;          // ticks per second
    private static final double COARSE_STEP = 250;       // ticks per second
    private static final double MAX_VELOCITY = 2800;     // about the fastest a 6000 rpm motor (28 ticks/rev) spins

    private Shooter shooter;
    private Transfer transfer;   // null if there's no "transfer" motor in the config

    private boolean on = false;
    private double targetVelocity = 1200;   // ticks/s, starts at ShotTable's first row
    private final ElapsedTime spinUpTimer = new ElapsedTime();
    private double spinUpSeconds = -1;      // how long the last spin-up took, or -1 if it isn't up to speed yet

    @Override
    public void init() {
        shooter = new Shooter(hardwareMap);

        // The feed is optional, so this still runs with the flywheels on their own.
        if (hardwareMap.tryGet(DcMotorEx.class, "transfer") != null) {
            transfer = new Transfer(hardwareMap);
        }
    }

    @Override
    public void start() {
        // Throw away button presses from init so the flywheels don't switch on by themselves.
        gamepad1.yWasPressed();
        gamepad1.rightBumperWasPressed();
        gamepad1.leftBumperWasPressed();
        gamepad1.dpadUpWasPressed();
        gamepad1.dpadDownWasPressed();
    }

    @Override
    public void loop() {
        updateFlywheels();
        updateFeed();
    }

    // ---------------- Flywheels ----------------

    private void updateFlywheels() {
        if (gamepad1.yWasPressed()) {
            on = !on;
            restartSpinUpTimer();
        }

        double oldVelocity = targetVelocity;
        if (gamepad1.rightBumperWasPressed()) {
            targetVelocity += FINE_STEP;
        }
        if (gamepad1.leftBumperWasPressed()) {
            targetVelocity -= FINE_STEP;
        }
        if (gamepad1.dpadUpWasPressed()) {
            targetVelocity += COARSE_STEP;
        }
        if (gamepad1.dpadDownWasPressed()) {
            targetVelocity -= COARSE_STEP;
        }
        targetVelocity = Range.clip(targetVelocity, 0.0, MAX_VELOCITY);
        if (targetVelocity != oldVelocity) {
            restartSpinUpTimer();   // time how long the new speed takes too
        }

        // Speed can be changed while off; it's only sent while the flywheels are on.
        if (on) {
            shooter.shoot(targetVelocity);
        } else {
            shooter.stop();
        }

        if (on && spinUpSeconds < 0 && shooter.isAtSpeed()) {
            spinUpSeconds = spinUpTimer.seconds();
        }

        telemetry.addData("Flywheels", on ? "ON" : "off");
        telemetry.addData("Speed setting (ticks/s)", "%.0f", targetVelocity);
        if (spinUpSeconds >= 0) {
            telemetry.addData("Spin-up time (s)", "%.2f", spinUpSeconds);
        } else if (on) {
            telemetry.addData("Spin-up time (s)", "spinning up... %.1f", spinUpTimer.seconds());
        } else {
            telemetry.addData("Spin-up time (s)", "press Y");
        }
        shooter.addTelemetry(telemetry);
    }

    private void restartSpinUpTimer() {
        spinUpTimer.reset();
        spinUpSeconds = -1;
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
