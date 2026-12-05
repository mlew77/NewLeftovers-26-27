package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.utilities.Alliance;

@Autonomous(name = "Auto: Red Net Park", group = "Red Alliance")
public class AutoRedNet extends auton {
    @Override
    public void init() {
        alliance = Alliance.RED;
        startPosition = StartPosition.NET_ZONE;
        super.init();
    }
}
