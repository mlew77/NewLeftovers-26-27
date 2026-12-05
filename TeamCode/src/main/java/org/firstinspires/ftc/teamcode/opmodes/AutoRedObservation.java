package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.utilities.Alliance;

@Autonomous(name = "Auto: Red Observation Park", group = "Red Alliance")
public class AutoRedObservation extends auton {
    @Override
    public void init() {
        alliance = Alliance.RED;
        startPosition = StartPosition.OBSERVATION_ZONE;
        super.init();
    }
}
