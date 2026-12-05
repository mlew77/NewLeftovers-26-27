package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Drive;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/*

 *   - Drive (Mecanum via Pedro Pathing)
 *   - Intake (Pick up balls)
 *   - Shooter (Flywheel shooting)
 *   - Transfer (Feed balls from intake to shooter)
 *
 * Controls (Gamepad 1):
 *   Left Stick Y / X ..... Drive forward / backward, strafe left / right
 *   Right Stick X ........ Turn left / right
 *   Right Bumper / B ..... Intake IN & Transfer FEED (pick up balls)
 *   Left Bumper .......... Eject / Clear jam (Intake OUT & Transfer REVERSE)
 *   X (toggle) / RT ...... Shooter ON / OFF & Transfer FEED
 */
@TeleOp(name = "teleop")
public class teleop extends OpMode {

    // Target velocity for the shooter flywheel in ticks/second (adjust as needed for distance)
    private static final double SHOOTER_TARGET_VELOCITY = 750;

    private Drive drive;
    private Intake intake;
    private Shooter shooter;
    private Transfer transfer;

    private boolean shooterOn = false;

    @Override
    public void init() {
        drive = new Drive(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        transfer = new Transfer(hardwareMap);
    }

    @Override
    public void start() {
        // Clear button toggles from init phase
        gamepad1.xWasPressed();
        gamepad1.bWasPressed();
        gamepad1.aWasPressed();
        gamepad1.yWasPressed();
    }

    @Override
    public void loop() {
        transfer.update();

        updateDrive();
        updateIntakeAndTransfer();
        updateShooter();

        drive.update();

        addTelemetry();
    }

    // ---------------- Drive Control ----------------

    private void updateDrive() {
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;

        drive.drive(forward, strafe, turn);
    }

    // ---------------- Intake & Transfer Control ----------------

    private void updateIntakeAndTransfer() {
        boolean intakeIn = gamepad1.right_bumper || gamepad1.b;
        boolean eject = gamepad1.left_bumper;
        boolean shooting = shooterOn || (gamepad1.right_trigger > 0.1);

        // Intake controls
        if (eject) {
            intake.out();
        } else if (intakeIn) {
            intake.in();
        } else {
            intake.stop();
        }

        // Transfer controls
        if (eject) {
            transfer.reverse();
        } else if (shooting) {
            // Feed balls into the flywheel while shooting
            transfer.feed();
        } else if (intakeIn) {
            // Feed balls from intake through transfer
            transfer.feed();
        } else {
            transfer.stop();
        }
    }

    // ---------------- Shooter Control ----------------

    private void updateShooter() {
        // X button toggles shooter flywheel on/off
        if (gamepad1.xWasPressed()) {
            shooterOn = !shooterOn;
        }

        boolean shooting = shooterOn || (gamepad1.right_trigger > 0.1);

        if (shooting) {
            shooter.shoot(SHOOTER_TARGET_VELOCITY);
        } else {
            shooter.stop();
        }
    }

    // ---------------- Telemetry ----------------

    private void addTelemetry() {
        telemetry.addData("Shooter Toggle (X / RT)", shooterOn ? "ON" : "OFF");
        telemetry.addData("Intake (RB / B)", (gamepad1.right_bumper || gamepad1.b) ? "IN" : (gamepad1.left_bumper ? "EJECT" : "OFF"));

        drive.addTelemetry(telemetry);
        shooter.addTelemetry(telemetry);
        transfer.addTelemetry(telemetry);
    }
}
