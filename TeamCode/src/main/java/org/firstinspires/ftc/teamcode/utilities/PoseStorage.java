package org.firstinspires.ftc.teamcode.utilities;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/*
 * Carries the robot's field pose from auton into TeleOp.
 *
 * Usage:
 *   Auton init():  follower.setPose(START_POSE);        // auton has to start from a known pose
 *   Auton loop():  PoseStorage.save(follower.pose());   // every loop, so it's saved wherever auto ends
 *   TeleOp init(): if (PoseStorage.hasPose()) follower.setPose(PoseStorage.getPose());
 *
 * Static fields stay in memory between OpModes as long as the Robot Controller app keeps running.
 * They're wiped if the app restarts or the Control Hub loses power; then hasPose() is false.
 */
public final class PoseStorage {

    private static Pose pose = null;   // last pose auton saved, or null if it hasn't saved one
    private static final ElapsedTime sinceSaved = new ElapsedTime();

    private PoseStorage() {}


    public static void save(Pose currentPose) {
        pose = currentPose;   // a Pose can't change after it's made, so keeping the reference is safe
        sinceSaved.reset();
    }

    public static boolean hasPose() {
        return pose != null;
    }

    public static Pose getPose() {
        return pose;
    }

    public static double secondsSinceSaved() {
        return hasPose() ? sinceSaved.seconds() : Double.POSITIVE_INFINITY;
    }

    public static void addTelemetry(Telemetry t) {
        if (!hasPose()) {
            t.addData("Saved pose", "none (auton hasn't saved one since the app started)");
            return;
        }
        t.addData("Saved pose", "x %.1f, y %.1f, heading %.0f deg (%.0f s ago)",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()), secondsSinceSaved());
    }
}
