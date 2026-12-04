package org.firstinspires.ftc.teamcode.testopmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.ShooterAngle;

/*
 * Bench test for the hood (ShooterAngle) on its own.
 *
 * Setting it up (in this order the first time; the constants are all in ShooterAngle):
 *   1. Tap the right bumper a few times (1 degree each). The hood should tilt up. If it goes
 *      down, set REVERSED = true.
 *   2. Press A (0 degrees), then nudge zero until the hood just rests on its bottom stop without
 *      the servo buzzing. Copy "Hood zero position" into ZERO_POSITION.
 *   3. Step up toward the top stop. Set MAX_ANGLE a few degrees short of where the hood stops
 *      moving. This test can't go past the current MAX_ANGLE, so raise it first if you need to.
 *
 * To fill in ShotTable, use Shooter Test instead: it runs the flywheel and turret too.
 *
 * Controls (gamepad 1)
 *   D-pad up / down ...... hood up / down 5 degrees
 *   Right / left bumper .. hood up / down 1 degree
 *   A .................... zero (all the way down)
 *   D-pad right / left ... nudge zero up / down 1 degree
 *   B / X ................ nudge zero up / down 10 degrees
 */
@TeleOp(name = "Shooter Angle Test", group = "Test")
public class ShooterAngleTest extends OpMode {

    private static final double COARSE_STEP_DEG = 5;
    private static final double FINE_STEP_DEG = 1;
    private static final double ZERO_FINE_STEP_DEG = 1;
    private static final double ZERO_COARSE_STEP_DEG = 10;

    private ShooterAngle hood;
    private double angle = 0.0;   // degrees above zero

    @Override
    public void init() {
        hood = new ShooterAngle(hardwareMap);
    }

    @Override
    public void start() {
        // Throw away button presses from init so the hood doesn't jump when you press start.
        gamepad1.dpadUpWasPressed();
        gamepad1.dpadDownWasPressed();
        gamepad1.dpadLeftWasPressed();
        gamepad1.dpadRightWasPressed();
        gamepad1.leftBumperWasPressed();
        gamepad1.rightBumperWasPressed();
        gamepad1.aWasPressed();
        gamepad1.bWasPressed();
        gamepad1.xWasPressed();
    }

    @Override
    public void loop() {
        // Nudging zero moves the hood with it, so press A first when you're setting zero.
        if (gamepad1.dpadRightWasPressed()) {
            hood.nudgeZero(ZERO_FINE_STEP_DEG);
        }
        if (gamepad1.dpadLeftWasPressed()) {
            hood.nudgeZero(-ZERO_FINE_STEP_DEG);
        }
        if (gamepad1.bWasPressed()) {
            hood.nudgeZero(ZERO_COARSE_STEP_DEG);
        }
        if (gamepad1.xWasPressed()) {
            hood.nudgeZero(-ZERO_COARSE_STEP_DEG);
        }

        if (gamepad1.dpadUpWasPressed()) {
            angle += COARSE_STEP_DEG;
        }
        if (gamepad1.dpadDownWasPressed()) {
            angle -= COARSE_STEP_DEG;
        }
        if (gamepad1.rightBumperWasPressed()) {
            angle += FINE_STEP_DEG;
        }
        if (gamepad1.leftBumperWasPressed()) {
            angle -= FINE_STEP_DEG;
        }
        if (gamepad1.aWasPressed()) {
            angle = 0.0;
        }

        // ShooterAngle holds the hood between 0 and MAX_ANGLE; read the angle back so this does too.
        hood.setAngle(angle);
        angle = hood.getAngle();

        hood.addTelemetry(telemetry);
        telemetry.addData("Hood zero position", "%.3f", hood.getZeroPosition());
        telemetry.addData("Hood max angle (deg)", "%.0f", ShooterAngle.MAX_ANGLE);
    }
}
