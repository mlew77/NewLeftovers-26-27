package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.*;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Transfer {

    private final DcMotorEx transfer;

    private RevColorSensorV3 tracker;

    private static final int maxBalls = 4;

    private static final double ballPresent = 3.0; //tune, double is centimeters

    private static final double ballAbsent = 4.0;

    private int ballCount = 0;

    private boolean ballPresence = false;
    private double lastDistance = 0;

    public Transfer(HardwareMap hardwareMap){

        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        tracker = hardwareMap.tryGet(RevColorSensorV3.class, "tracker");



    }
    public void update() {
        if (tracker == null) return;

        lastDistance = tracker.getDistance(DistanceUnit.CM);

        if (!ballPresence && lastDistance < ballPresent) {
            ballPresence = true;                              // a new ball just arrived
            ballCount = Math.min(ballCount + 1, maxBalls);
        } else if (ballPresence && lastDistance > ballAbsent) {
            ballPresence = false;                             // it has fully passed
        }
    }

    public int getBallCount() { return ballCount; }
    public boolean isFull()   { return ballCount >= maxBalls; }

    /** Call once for each ball that leaves the robot. */
    public void removeBall() { ballCount = Math.max(ballCount - 1, 0); }

    /** For a driver to correct the count if it drifts. */
    public void setBallCount(int count) { ballCount = Math.max(0, Math.min(count, maxBalls)); }

    public void addTelemetry(Telemetry t) {
        t.addData("Balls", "%d / %d", ballCount, maxBalls);
        t.addData("Tracker (cm)", tracker == null ? "NOT CONNECTED" : String.format("%.1f", lastDistance));
    }

}
