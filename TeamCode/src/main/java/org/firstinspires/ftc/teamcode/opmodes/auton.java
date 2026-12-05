package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.subsystems.Drive;
import org.firstinspires.ftc.teamcode.utilities.Alliance;
import org.firstinspires.ftc.teamcode.utilities.PoseStorage;

/**
 * Universal Parking Autonomous OpMode using PedroPathing.
 *
 * Driver can select Alliance (Blue/Red) and Starting Position (Observation / Net Zone / Straight Park)
 * during init phase using gamepad1:
 *   X ................ Select BLUE Alliance
 *   B ................ Select RED Alliance
 *   D-Pad UP ......... Select OBSERVATION Zone Park
 *   D-Pad DOWN ....... Select NET Zone / Submersible Park
 *   D-Pad LEFT/RIGHT . Select SIMPLE STRAIGHT Park (Relative 24" drive)
 */
@Autonomous(name = "Universal Park Auton", group = "Autonomous")
public class auton extends OpMode {

    public enum StartPosition {
        OBSERVATION_ZONE,
        NET_ZONE,
        SIMPLE_STRAIGHT
    }

    // Default configuration (can be changed on gamepad during init_loop, or overridden by child classes)
    protected Alliance alliance = Alliance.BLUE;
    protected StartPosition startPosition = StartPosition.OBSERVATION_ZONE;

    // Field Poses (inches & radians)
    // Blue Alliance
    public static Pose BLUE_OBSERVATION_START = new Pose(135.0, 36.0, Math.toRadians(180));
    public static Pose BLUE_OBSERVATION_PARK  = new Pose(135.0, 12.0, Math.toRadians(180));

    public static Pose BLUE_NET_START         = new Pose(135.0, 108.0, Math.toRadians(180));
    public static Pose BLUE_NET_PARK          = new Pose(108.0, 108.0, Math.toRadians(180));

    // Red Alliance
    public static Pose RED_OBSERVATION_START  = new Pose(9.0, 108.0, Math.toRadians(0));
    public static Pose RED_OBSERVATION_PARK   = new Pose(9.0, 132.0, Math.toRadians(0));

    public static Pose RED_NET_START          = new Pose(9.0, 36.0, Math.toRadians(0));
    public static Pose RED_NET_PARK           = new Pose(36.0, 36.0, Math.toRadians(0));

    // Simple Relative Park (starts at (0,0,0) and drives forward 24 inches)
    public static Pose RELATIVE_START         = new Pose(0.0, 0.0, Math.toRadians(0));
    public static Pose RELATIVE_PARK          = new Pose(24.0, 0.0, Math.toRadians(0));

    // Subsystems & State
    private Drive drive;
    private Pose startPose;
    private Pose targetParkPose;
    private boolean pathStarted = false;

    @Override
    public void init() {
        drive = new Drive(hardwareMap);
        telemetry.addData("Status", "Initialized. Use Gamepad 1 to select settings or choose a specific OpMode.");
    }

    @Override
    public void init_loop() {
        // Gamepad selection during INIT
        if (gamepad1.x) {
            alliance = Alliance.BLUE;
        } else if (gamepad1.b) {
            alliance = Alliance.RED;
        }

        if (gamepad1.dpad_up) {
            startPosition = StartPosition.OBSERVATION_ZONE;
        } else if (gamepad1.dpad_down) {
            startPosition = StartPosition.NET_ZONE;
        } else if (gamepad1.dpad_left || gamepad1.dpad_right) {
            startPosition = StartPosition.SIMPLE_STRAIGHT;
        }

        telemetry.addData("Selected Alliance", alliance);
        telemetry.addData("Selected Start Position", startPosition);
        telemetry.addData("Instructions", "Press START when ready.");
    }

    @Override
    public void start() {
        // Determine start & park poses based on selected parameters
        if (startPosition == StartPosition.SIMPLE_STRAIGHT) {
            startPose = RELATIVE_START;
            targetParkPose = RELATIVE_PARK;
        } else if (alliance == Alliance.BLUE) {
            if (startPosition == StartPosition.OBSERVATION_ZONE) {
                startPose = BLUE_OBSERVATION_START;
                targetParkPose = BLUE_OBSERVATION_PARK;
            } else {
                startPose = BLUE_NET_START;
                targetParkPose = BLUE_NET_PARK;
            }
        } else { // RED
            if (startPosition == StartPosition.OBSERVATION_ZONE) {
                startPose = RED_OBSERVATION_START;
                targetParkPose = RED_OBSERVATION_PARK;
            } else {
                startPose = RED_NET_START;
                targetParkPose = RED_NET_PARK;
            }
        }

        // Set initial pose for odometry / localizer
        drive.setPose(startPose);

        // Build straight-line trajectory to park pose
        Path parkPath = line(startPose, targetParkPose).constant(targetParkPose.heading());

        // Command PedroPathing to follow the trajectory
        drive.followPath(parkPath);
        pathStarted = true;
    }

    @Override
    public void loop() {
        drive.update();

        if (pathStarted && !drive.isBusy()) {
            drive.hold(targetParkPose);
        }

        // Continually update PoseStorage so TeleOp gets the end pose
        PoseStorage.save(drive.getPose());

        telemetry.addData("Alliance", alliance);
        telemetry.addData("Start Position", startPosition);
        telemetry.addData("Auton Busy", drive.isBusy());
        drive.addTelemetry(telemetry);
    }
}
