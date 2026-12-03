package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.*;

import org.firstinspires.ftc.robotcore.external.Telemetry;


public class Intake {

    private final DcMotorEx intake;

    public Intake(HardwareMap hardwareMap) {

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void in(){

        intake.setPower(1.0);

    }
    public void out(){

        intake.setPower(-1.0);

    }
    public void stop(){

        intake.setPower(0);


    }
    private void setPower(double power){


            intake.setPower(power);

    }


}
