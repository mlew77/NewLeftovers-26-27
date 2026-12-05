package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.utilities.Alliance;

@Autonomous(name = "Auto: Blue Observation Park", group = "Blue Alliance")
public class AutoBlueObservation extends auton {
    @Override
    public void init() {
        alliance = Alliance.BLUE;
        startPosition = StartPosition.OBSERVATION_ZONE;
        super.init();
    }
}
