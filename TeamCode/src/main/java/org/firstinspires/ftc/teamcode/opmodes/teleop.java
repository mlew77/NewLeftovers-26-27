package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.Drive;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Rotator;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.ShooterAngle;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.firstinspires.ftc.teamcode.utilities.Alliance;
import org.firstinspires.ftc.teamcode.utilities.PoseStorage;
import org.firstinspires.ftc.teamcode.utilities.ShotTable;

/*
 * Before pressing start (init)
 *   X ..................... blue alliance (default)
 *   B ..................... red alliance
 *
 * Controls (gamepad 1)
 *   Left stick ............ drive / strafe
 *   Right stick X ......... turn (heading holds when you let go)
 *   Right trigger (hold) .. turn the whole robot to face the hive
 *   A ..................... reset pose to (0, 0, 0): press it at your start spot
 *   B ..................... toggle intake + transfer
 *   X ..................... start / stop shooting
 *                           (turret aims -> shooter spins up -> transfer feeds once up to speed)
 *   Left bumper (hold) .... run intake + transfer backward to clear a jam
 *
 * Shooter speed and hood angle come from ShotTable, looked up by the distance to the hive.
 * The transfer only feeds while the turret can reach the hive. If the hive is past the turret's
 * limit, telemetry says so: hold the right trigger to face it.
 */
@TeleOp(name = "teleop")
public class teleop extends OpMode {

    // ---------------- Tuning ----------------
    private static final double STICK_DEADZONE = 0.05;       // ignore drive stick input below this
    private static final double TURN_DEADZONE = 0.05;        // ignore turn stick input below this

    private static final double HEADING_KP = 2.0;            // turn power per radian of heading error
    private static final double HEADING_TOLERANCE = 0.02;    // radians (~1 degree) counted as "on target"

    // Hive points (inches), in the same coordinates as the robot's pose. Right now that means: park at
    // your start spot and press A (the pose becomes 0, 0, 0), then measure from there:
    //   X = inches forward, Y = inches to the left (the way the robot was facing when you pressed A).
    // Once auton saves poses with PoseStorage, re-measure these in auton's coordinates instead.
    private static final double BLUE_HIVE_X = 64.3;          // measured from blue's start spot
    private static final double BLUE_HIVE_Y = 58.8;
    // Red: NOT MEASURED YET. This is blue's point mirrored (Y flipped), which is only right if red's
    // start spot is the mirror image of blue's. Measure it, then set RED_HIVE_MEASURED to true.
    private static final double RED_HIVE_X = 64.3;
    private static final double RED_HIVE_Y = -58.8;
    private static final boolean RED_HIVE_MEASURED = false;

    // Fire anyway after this long, in case the shooter never quite gets inside Shooter's speed tolerance.
    private static final double MAX_SPINUP_SECONDS = 1.5;

    // Only use a pose saved by auton if it's this fresh; anything older is from some other run.
    private static final double MAX_SAVED_POSE_AGE_SECONDS = 60;

    // ---------------- Subsystems ----------------
    private Drive drive;
    private Intake intake;
    private Transfer transfer;
    private Shooter shooter;
    private ShooterAngle hood;
    private Rotator rotator;
    private Vision vision;

    // ---------------- State ----------------
    private enum ShotState { IDLE, SPINNING_UP, FIRING }

    private Alliance alliance = Alliance.BLUE;
    private double targetHeading = 0.0;      // heading the robot is trying to hold or face (radians)
    private boolean holdingHeading = false;  // true once the turn stick is released and a heading is locked
    private boolean intakeOn = false;
    private ShotState shotState = ShotState.IDLE;
    private final ElapsedTime shotTimer = new ElapsedTime();   // time since spin-up started
    private String poseSource = "";

    @Override
    public void init() {
        drive = new Drive(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        hood = new ShooterAngle(hardwareMap);
        rotator = new Rotator(hardwareMap);
        vision = new Vision(hardwareMap);
        vision.setAlliance(alliance);

        // Pick up where auton left off, if it just saved a pose.
        if (PoseStorage.hasPose() && PoseStorage.secondsSinceSaved() < MAX_SAVED_POSE_AGE_SECONDS) {
            drive.setPose(PoseStorage.getPose());
            poseSource = "from auton";
        } else {
            poseSource = "(0, 0, 0): press A at your start spot";
        }
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) {
            setAlliance(Alliance.BLUE);
        }
        if (gamepad1.bWasPressed()) {
            setAlliance(Alliance.RED);
        }

        telemetry.addData("Alliance", "%s   (X = blue, B = red)", alliance);
        if (!hiveMeasured()) {
            telemetry.addLine("!! Red hive point is a guess: measure it (RED_HIVE in teleop)");
        }
        telemetry.addData("Starting pose", poseSource);
    }

    @Override
    public void start() {
        // Throw away button presses from init, so the X that picked blue doesn't also start shooting
        // and a stray A doesn't wipe a pose that came from auton.
        gamepad1.aWasPressed();
        gamepad1.bWasPressed();
        gamepad1.xWasPressed();

        // Start out holding whatever heading the robot is facing.
        targetHeading = drive.getPose().heading();
        hood.zero();   // hood all the way down (the hood servo is limp until this)
    }

    @Override
    public void loop() {
        // A: you're at the start spot, so zero the pose (the hive points above are measured from here).
        if (gamepad1.aWasPressed()) {
            drive.setPose(Pose.zero());
            targetHeading = 0.0;
        }

        Pose pose = drive.getPose();
        transfer.update();   // counts balls coming in
        vision.update();

        updateDrive(pose);
        updateShooter(pose);
        updateIntakeAndTransfer();

        drive.update();      // reads odometry and sends the drive powers

        addTelemetry(pose);
    }

    // ---------------- Drive ----------------

    private void updateDrive(Pose pose) {
        // Sticks are negated so pushing forward/left gives positive values.
        double forward = deadzone(-gamepad1.left_stick_y, STICK_DEADZONE);
        double strafe = deadzone(-gamepad1.left_stick_x, STICK_DEADZONE);
        double turnInput = -gamepad1.right_stick_x;
        boolean aiming = gamepad1.right_trigger_pressed;

        double heading = pose.heading();

        double turn;
        if (aiming) {
            // Right trigger held: turn the whole robot to face the hive.
            targetHeading = Math.atan2(hiveY() - pose.y(), hiveX() - pose.x());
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

        drive.drive(forward, strafe, turn);
    }

    /** P-controller on heading. Returns turn power, or 0 once within tolerance. */
    private double turnToward(double target, double current) {
        double error = normalizeAngle(target - current);
        if (Math.abs(error) < HEADING_TOLERANCE) {
            return 0.0;
        }
        return Range.clip(error * HEADING_KP, -1.0, 1.0);
    }

    // ---------------- Shooting sequence ----------------
    //
    //   IDLE --(X)--> SPINNING_UP --(up to speed or timeout)--> FIRING --(X)--> IDLE
    //   Pressing X during SPINNING_UP also cancels back to IDLE.

    private void updateShooter(Pose pose) {
        // X starts the sequence, or stops it if it's already running.
        if (gamepad1.xWasPressed()) {
            if (shotState == ShotState.IDLE) {
                shotState = ShotState.SPINNING_UP;
                shotTimer.reset();
            } else {
                if (shotState == ShotState.FIRING) {
                    transfer.setBallCount(0);   // assume everything got shot
                }
                shotState = ShotState.IDLE;
                shooter.stop();
            }
        }

        if (shotState == ShotState.IDLE) {
            // Not shooting: point the turret straight forward. The hood stays where it was.
            rotator.center();
            return;
        }

        // Keep the turret on the hive and match speed + hood to the distance, even while driving.
        double distance = distanceToHive(pose);
        shooter.shoot(ShotTable.velocity(distance));
        hood.setPosition(ShotTable.hoodPosition(distance));
        rotator.aimAt(pose, hiveX(), hiveY());

        // Move on to firing once the shooter is up to speed (or we've waited long enough).
        if (shotState == ShotState.SPINNING_UP
                && (shooter.isAtSpeed() || shotTimer.seconds() >= MAX_SPINUP_SECONDS)) {
            shotState = ShotState.FIRING;
        }
    }

    // ---------------- Intake + transfer ----------------

    private void updateIntakeAndTransfer() {
        // B toggles the intake (and the transfer with it, when not shooting).
        if (gamepad1.bWasPressed()) {
            intakeOn = !intakeOn;
        }

        // Left bumper held: run everything backward to clear a jam. Beats everything else.
        boolean ejecting = gamepad1.left_bumper;

        if (ejecting) {
            intake.out();
        } else if (intakeOn) {
            intake.in();
        } else {
            intake.stop();
        }

        if (ejecting) {
            transfer.reverse();
        } else if (shotState == ShotState.FIRING && rotator.isOnTarget()) {
            transfer.feed();   // up to speed and aimed: feed balls into the shooter
        } else if (shotState != ShotState.IDLE) {
            transfer.stop();   // spinning up, or the hive is past the turret's limit: hold balls back
        } else if (intakeOn) {
            transfer.feed();   // not shooting: transfer follows the intake toggle (B)
        } else {
            transfer.stop();
        }
    }

    // ---------------- Telemetry ----------------

    private void addTelemetry(Pose pose) {
        telemetry.addData("Alliance", alliance);
        if (!hiveMeasured()) {
            telemetry.addLine("!! Red hive point is a guess: measure it (RED_HIVE in teleop)");
        }
        telemetry.addData("Shot state", shotState);
        if (shotState != ShotState.IDLE && !rotator.isOnTarget()) {
            telemetry.addLine(">> Hive is past the turret's limit: hold RT to face it");
        }
        telemetry.addData("Hive distance (in)", "%.1f", distanceToHive(pose));
        telemetry.addData("Hive angle (deg, + = left)", "%.1f",
                Math.toDegrees(Rotator.angleTo(pose, hiveX(), hiveY())));
        telemetry.addData("Intake", intakeOn ? "on" : "off");
        telemetry.addData("Target heading (deg)", "%.1f", Math.toDegrees(targetHeading));

        drive.addTelemetry(telemetry);
        shooter.addTelemetry(telemetry);
        hood.addTelemetry(telemetry);
        rotator.addTelemetry(telemetry);
        transfer.addTelemetry(telemetry);
        vision.addTelemetry(telemetry);
    }

    // ---------------- Hive ----------------

    private double hiveX() {
        return alliance == Alliance.RED ? RED_HIVE_X : BLUE_HIVE_X;
    }

    private double hiveY() {
        return alliance == Alliance.RED ? RED_HIVE_Y : BLUE_HIVE_Y;
    }

    /** False while this alliance's hive point is still a guess. */
    private boolean hiveMeasured() {
        return alliance == Alliance.BLUE || RED_HIVE_MEASURED;
    }

    /** Floor distance from the robot's center to the hive point, in inches. ShotTable rows use this. */
    private double distanceToHive(Pose pose) {
        return Math.hypot(hiveX() - pose.x(), hiveY() - pose.y());
    }

    // ---------------- Helpers ----------------

    private void setAlliance(Alliance newAlliance) {
        if (newAlliance != alliance) {
            alliance = newAlliance;
            vision.setAlliance(alliance);   // switches the Limelight to this alliance's hive pipeline
        }
    }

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
