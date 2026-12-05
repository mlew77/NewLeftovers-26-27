package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Auto: Simple Straight Park", group = "Universal")
public class AutoSimplePark extends auton {
    @Override
    public void init() {
        startPosition = StartPosition.SIMPLE_STRAIGHT;
        super.init();
    }
}
