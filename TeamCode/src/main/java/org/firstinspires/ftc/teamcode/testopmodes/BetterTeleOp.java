package org.firstinspires.ftc.teamcode.testopmodes;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Rotator;
import org.firstinspires.ftc.teamcode.utilities.PoseStorage;

/*
 * Controls (gamepad 1)
 *   Left stick ............ drive / strafe
 *   Right stick X ......... turn (heading holds when you let go)
 *   Right trigger (hold) .. turn the whole robot to face the hive
 *   A ..................... reset pose to (0, 0, 0)
 *   B ..................... toggle intake + transfer
 *   X ..................... start / stop shooting
 *                           (aims turret -> spins up shooter -> feeds with transfer once up to speed)
 */
@TeleOp(name = "BetterTeleOp")
public class BetterTeleOp extends OpMode {

    // ---------------- Tuning ----------------
    private static final double STICK_DEADZONE = 0.05;       // ignore drive stick input below this
    private static final double TURN_DEADZONE = 0.05;        // ignore turn stick input below this

    private static final double HEADING_KP = 2.0;            // turn power per radian of heading error
    private static final double HEADING_TOLERANCE = 0.02;    // radians (~1 degree) counted as "on target"

    private static final double HIVE_X = 64.3;               // hive position (inches) for right-trigger aim and the turret
    private static final double HIVE_Y = 58.8;

    private static final double INTAKE_POWER = 1.0;
    private static final double TRANSFER_POWER = 1.0;
    private static final double SHOOTER_POWER = 0.3;
    private static final double HOOD_SHOOT_ANGLE = 75;       // degrees
    private static final double HOOD_SERVO_RANGE = 300;      // degrees the hood servo covers from 0.0 to 1.0

    // Shooter counts as "up to speed" once shooter1's encoder reads at least this (ticks per second).
    // Placeholder: spin the shooter, read "Shooter Velocity" on telemetry, and set this to ~95% of it.
    private static final double SHOOTER_READY_VELOCITY = 800;
    // Fire anyway after this long, so shooting still works if the encoder isn't plugged in.
    private static final double MAX_SPINUP_SECONDS = 1.5;

    // ---------------- Hardware ----------------
    private Follower follower;
    private DcMotor intake;
    private DcMotor transfer;
    private DcMotorEx shooter1;   // DcMotorEx so we can read its velocity
    private DcMotorEx shooter2;
    private Servo hood;
    private Rotator rotator;      // turns the shooter

    // ---------------- State ----------------
    private enum ShotState { IDLE, SPINNING_UP, FIRING }

    private double targetHeading = 0.0;      // heading the robot is trying to hold or face (radians)
    private boolean holdingHeading = false;  // true once the turn stick is released and a heading is locked
    private boolean intakeOn = false;
    private double hoodAngle = 0.0;          // degrees
    private ShotState shotState = ShotState.IDLE;
    private final ElapsedTime shotTimer = new ElapsedTime();   // time since spin-up started

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        // Start where auton left off. If auton didn't save a pose, keep whatever the Pinpoint already has.
        if (PoseStorage.hasPose()) {
            follower.setPose(PoseStorage.getPose());
        }
        PoseStorage.addTelemetry(telemetry);

        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        hood = hardwareMap.get(Servo.class, "shootangle");
        rotator = new Rotator(hardwareMap);

        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter1.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter2.setDirection(DcMotorSimple.Direction.FORWARD);
    }

    @Override
    public void start() {
        // Start out holding whatever heading the robot is facing.
        targetHeading = follower.pose().heading();
    }

    @Override
    public void loop() {
        updateDrive();
        updateIntake();
        updateShooter();
        updateTransfer();
        follower.update();
    }

    // ---------------- Drive ----------------

    private void updateDrive() {
        // A: reset the robot's position and heading to zero.
        if (gamepad1.a) {
            follower.setX(0);
            follower.setY(0);
            follower.setHeading(0);
            targetHeading = 0.0;
        }

        // Sticks are negated so pushing forward/left gives positive values.
        double forward = deadzone(-gamepad1.left_stick_y, STICK_DEADZONE);
        double strafe = deadzone(-gamepad1.left_stick_x, STICK_DEADZONE);
        double turnInput = -gamepad1.right_stick_x;
        boolean aiming = gamepad1.right_trigger_pressed;

        double x = follower.pose().x();
        double y = follower.pose().y();
        double heading = follower.pose().heading();

        double turn;
        if (aiming) {
            // Right trigger held: turn the whole robot to face the hive.
            targetHeading = Math.atan2(HIVE_Y - y, HIVE_X - x);
            holdingHeading = false;
            turn = turnToward(targetHeading, heading);
        } else if (Math.abs(turnInput) > TURN_DEADZONE) {
            // Driver is turning manually.
            targetHeading = heading;
            holdingHeading = false;
            turn = turnInput;
        } else {
            // Turn stick released: lock the current heading and hold it.
            if (!holdingHeading) {
                targetHeading = heading;
                holdingHeading = true;
            }
            turn = turnToward(targetHeading, heading);
        }

        follower.manual(forward, strafe, turn);

        telemetry.addData("Aiming", aiming);
        telemetry.addData("Target Heading (deg)", Math.toDegrees(targetHeading));
        telemetry.addData("Current Heading (deg)", Math.toDegrees(heading));
        telemetry.addData("Turn Power", turn);
        telemetry.addData("X", x);
        telemetry.addData("Y", y);
    }

    /** P-controller on heading. Returns turn power, or 0 once within tolerance. */
    private double turnToward(double target, double current) {
        double error = normalizeAngle(target - current);
        if (Math.abs(error) < HEADING_TOLERANCE) {
            return 0.0;
        }
        return Range.clip(error * HEADING_KP, -1.0, 1.0);
    }

    // ---------------- Intake ----------------

    private void updateIntake() {
        // B toggles intake (and transfer, see updateTransfer).
        if (gamepad1.bWasPressed()) {
            intakeOn = !intakeOn;
        }

        intake.setPower(intakeOn ? INTAKE_POWER : 0.0);

        telemetry.addData("Intake", intakeOn);
    }

    // ---------------- Shooting sequence ----------------
    //
    //   IDLE --(X)--> SPINNING_UP --(up to speed or timeout)--> FIRING --(X)--> IDLE
    //   Pressing X during SPINNING_UP also cancels back to IDLE.

    private void updateShooter() {
        // X starts the sequence, or stops it if it's already running.
        if (gamepad1.xWasPressed()) {
            if (shotState == ShotState.IDLE) {
                shotState = ShotState.SPINNING_UP;
                shotTimer.reset();
            } else {
                shotState = ShotState.IDLE;
            }
        }

        double velocity = Math.abs(shooter1.getVelocity());

        // Move on to firing once the shooter is up to speed (or we've waited long enough).
        if (shotState == ShotState.SPINNING_UP
                && (velocity >= SHOOTER_READY_VELOCITY || shotTimer.seconds() >= MAX_SPINUP_SECONDS)) {
            shotState = ShotState.FIRING;
        }

        boolean shooting = shotState != ShotState.IDLE;

        if (shooting) {
            // Keep the turret on the hive the whole time, even while driving.
            rotator.aimAt(follower.pose(), HIVE_X, HIVE_Y);
            hoodAngle = HOOD_SHOOT_ANGLE;
        } else {
            // Not shooting: point the turret straight forward.
            rotator.center();
        }

        double shooterPower = shooting ? SHOOTER_POWER : 0.0;
        shooter1.setPower(shooterPower);
        shooter2.setPower(shooterPower);
        hood.setPosition(hoodAngle / HOOD_SERVO_RANGE);

        telemetry.addData("Shot State", shotState);
        telemetry.addData("Shooter Power", shooterPower);
        telemetry.addData("Shooter Velocity (ticks/s)", velocity);
        rotator.addTelemetry(telemetry);
        telemetry.addData("Hood Angle (deg)", hoodAngle);
    }

    // ---------------- Transfer ----------------

    private void updateTransfer() {
        boolean transferOn;
        if (shotState == ShotState.FIRING) {
            // Shooter is up to speed: feed balls in.
            transferOn = true;
        } else if (shotState == ShotState.SPINNING_UP) {
            // Hold balls back until the shooter is ready, even if the intake is on.
            transferOn = false;
        } else {
            // Not shooting: transfer follows the intake toggle (B).
            transferOn = intakeOn;
        }

        transfer.setPower(transferOn ? TRANSFER_POWER : 0.0);

        telemetry.addData("Transfer", transferOn);
    }

    // ---------------- Helpers ----------------

    /** Returns 0 if the value is inside the deadzone, otherwise the value unchanged. */
    private static double deadzone(double value, double deadzone) {
        return Math.abs(value) > deadzone ? value : 0.0;
    }

    /** Wraps an angle into the range -PI to PI radians. */
    private static double normalizeAngle(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }
}