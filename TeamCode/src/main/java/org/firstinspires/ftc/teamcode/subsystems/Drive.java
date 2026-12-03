package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;


public class Drive {

    private final Follower follower;

    public Drive(HardwareMap hardwareMap) {
        follower = Constants.create(hardwareMap);
    }


    public void update() {
        follower.update();
    }
    // for teleop
    public void drive(double forward, double strafe, double turn) {
        follower.manual(forward, strafe, turn);
    }


    public void driveFieldCentric(double forward, double strafe, double turn) {
        double heading = follower.pose().heading();
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);

        // Rotate the stick direction from field coordinates into robot coordinates.
        double robotForward = forward * cos + strafe * sin;
        double robotStrafe = -forward * sin + strafe * cos;

        follower.manual(robotForward, robotStrafe, turn);
    }


    public void resetHeading() {
        follower.setHeading(0);
    }

    // for auton

    /** Starts following a path. Keep calling {@link #update()} until {@link #isBusy()} is false. */
    public void followPath(Path path) {
        follower.follow(path);
    }

    public boolean isBusy() {
        return follower.isBusy();
    }

    public void hold(Pose pose) {
        follower.hold(pose);
    }

    // ---------------- Pose (from the Pinpoint) ----------------

    public Pose getPose() {
        return follower.pose();
    }

    public void setPose(Pose pose) {
        follower.setPose(pose);
    }

    public void addTelemetry(Telemetry t) {
        Pose pose = follower.pose();
        t.addData("X (in)", "%.2f", pose.x());
        t.addData("Y (in)", "%.2f", pose.y());
        t.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        t.addData("Drive mode", follower.mode());
    }
}
