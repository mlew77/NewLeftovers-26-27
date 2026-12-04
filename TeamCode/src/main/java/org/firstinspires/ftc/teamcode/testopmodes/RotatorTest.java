package org.firstinspires.ftc.teamcode.testopmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.Rotator;

/*
 * Bench test for the turret (Rotator) on its own. It goes through the same Rotator code teleop
 * aims with, so it checks the gear math and direction too.
 *
 * Checks:
 *   1. At 0 degrees (A) the shooter should point straight forward. If it doesn't, step it with
 *      the bumpers until it does, then copy "Rotator position" into CENTER_POSITION in Rotator.
 *   2. D-pad left should turn the shooter left. If it turns right, set REVERSED = true in Rotator.
 *   3. At each limit (X / B) the big gear should stop just short of its stop. If it hits, raise
 *      SERVO_LIMIT_MARGIN in Rotator. If there's room to spare, lower it.
 *
 * Controls (gamepad 1)
 *   D-pad left / right .. turn left / right 5 degrees
 *   Left / right bumper . turn left / right 1 degree
 *   X / B ............... all the way left / right
 *   A ................... straight forward (0 degrees)
 */
@TeleOp(name = "Rotator Test", group = "Test")
public class RotatorTest extends OpMode {

    private static final double COARSE_STEP_DEG = 5;
    private static final double FINE_STEP_DEG = 1;

    // How far the turret can turn each way. Rotator already stays a little short of the gear stop.
    private static final double LIMIT_DEG = Math.toDegrees(Rotator.MAX_ANGLE);

    private Rotator rotator;
    private double angle = 0.0;   // degrees, 0 = forward, positive = left

    @Override
    public void init() {
        rotator = new Rotator(hardwareMap);
    }

    @Override
    public void start() {
        // Throw away button presses from init so the turret doesn't jump when you press start.
        gamepad1.dpadLeftWasPressed();
        gamepad1.dpadRightWasPressed();
        gamepad1.leftBumperWasPressed();
        gamepad1.rightBumperWasPressed();
        gamepad1.xWasPressed();
        gamepad1.bWasPressed();
        gamepad1.aWasPressed();
    }

    @Override
    public void loop() {
        if (gamepad1.dpadLeftWasPressed()) {
            angle += COARSE_STEP_DEG;
        }
        if (gamepad1.dpadRightWasPressed()) {
            angle -= COARSE_STEP_DEG;
        }
        if (gamepad1.leftBumperWasPressed()) {
            angle += FINE_STEP_DEG;
        }
        if (gamepad1.rightBumperWasPressed()) {
            angle -= FINE_STEP_DEG;
        }
        if (gamepad1.xWasPressed()) {
            angle = LIMIT_DEG;
        }
        if (gamepad1.bWasPressed()) {
            angle = -LIMIT_DEG;
        }
        if (gamepad1.aWasPressed()) {
            angle = 0.0;
        }
        angle = Range.clip(angle, -LIMIT_DEG, LIMIT_DEG);

        rotator.setAngle(Math.toRadians(angle));

        telemetry.addData("Turret angle (deg, + = left)", "%.1f", angle);
        telemetry.addData("Turret limit (deg)", "+/- %.1f", LIMIT_DEG);
        rotator.addTelemetry(telemetry);
    }
}
