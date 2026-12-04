package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.utilities.Alliance;

/*
 * Where the hive is, and the angle and distance to it from the robot.
 * Rotator does the servo and gear math; this file is only field geometry.
 *
 * Usage:
 *   rotator.aimAt(pose, ShooterAim.hiveX(alliance), ShooterAim.hiveY(alliance));
 *   double distance = ShooterAim.distanceToHive(pose, alliance);   // what ShotTable looks up
 *
 * The hive points have to be in the same coordinates as the robot's pose. Right now that means:
 * park at your start spot and press A in teleop (the pose becomes 0, 0, 0), then measure from there.
 *   X = inches forward of the start spot, Y = inches to the left
 *   (forward and left the way the robot was facing when you pressed A).
 * Once auton saves poses with PoseStorage, re-measure these in auton's coordinates instead.
 */
public final class ShooterAim {

    // Blue hive, measured from blue's start spot (inches).
    public static final double BLUE_HIVE_X = 64.3;
    public static final double BLUE_HIVE_Y = 58.8;

    // Red hive: NOT MEASURED YET. This is blue's point mirrored (Y flipped), which is only right if
    // red's start spot is the mirror image of blue's. Measure it, then set RED_MEASURED to true.
    public static final double RED_HIVE_X = 64.3;
    public static final double RED_HIVE_Y = -58.8;
    public static final boolean RED_MEASURED = false;

    private ShooterAim() {}

    public static double hiveX(Alliance alliance) {
        return alliance == Alliance.RED ? RED_HIVE_X : BLUE_HIVE_X;
    }

    public static double hiveY(Alliance alliance) {
        return alliance == Alliance.RED ? RED_HIVE_Y : BLUE_HIVE_Y;
    }

    /** False while this alliance's hive point is still a guess. Teleop shows a warning. */
    public static boolean isMeasured(Alliance alliance) {
        return alliance == Alliance.BLUE || RED_MEASURED;
    }

    /** Field heading, in radians, that points the front of the robot at the hive. */
    public static double headingToHive(Pose robot, Alliance alliance) {
        return Math.atan2(hiveY(alliance) - robot.y(), hiveX(alliance) - robot.x());
    }

    /**
     * Angle from the robot's front to the hive, in radians (positive = left).
     * This is how far the turret has to turn. Handy for telemetry.
     */
    public static double angleToHive(Pose robot, Alliance alliance) {
        return Rotator.angleTo(robot, hiveX(alliance), hiveY(alliance));
    }

    /** Floor distance from the robot's center to the hive point, in inches. ShotTable rows use this. */
    public static double distanceToHive(Pose robot, Alliance alliance) {
        return Math.hypot(hiveX(alliance) - robot.x(), hiveY(alliance) - robot.y());
    }
}