package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.utilities.Alliance;

@Autonomous(name = "Auto: Blue Net Park", group = "Blue Alliance")
public class AutoBlueNet extends auton {
    @Override
    public void init() {
        alliance = Alliance.BLUE;
        startPosition = StartPosition.NET_ZONE;
        super.init();
    }
}
