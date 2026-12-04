package org.firstinspires.ftc.teamcode.utilities;
// for pid tuning
public class ShotTable {
    // {distance (in), flywheel velocity (ticks/s), hood servo position}
    // PLACEHOLDER numbers: replace every row with values you test on the robot.
    private static final double[][] SHOTS = {
            { 24, 1200, 0.30 },
            { 48, 1500, 0.45 },
            { 72, 1800, 0.55 },
            { 96, 2100, 0.60 },
    };

    public static double velocity(double distance)     { return lookup(distance, 1); }
    public static double hoodPosition(double distance) { return lookup(distance, 2); }

    /** Blends between the two nearest rows; uses the end rows outside the table. */
    private static double lookup(double distance, int column) {
        if (distance <= SHOTS[0][0]) return SHOTS[0][column];
        for (int i = 1; i < SHOTS.length; i++) {
            if (distance <= SHOTS[i][0]) {
                double t = (distance - SHOTS[i - 1][0]) / (SHOTS[i][0] - SHOTS[i - 1][0]);
                return SHOTS[i - 1][column] + t * (SHOTS[i][column] - SHOTS[i - 1][column]);
            }
        }
        return SHOTS[SHOTS.length - 1][column];
    }
}