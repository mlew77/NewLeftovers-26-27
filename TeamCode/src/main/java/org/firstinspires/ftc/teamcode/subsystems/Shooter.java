package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.*;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Shooter {

    private static final double SPEED_TOLERANCE = 50; //temporary

    private final DcMotorEx shooter1;

    private final DcMotorEx shooter2;

    private double targetVelo = 0;

    //running using encoder to have motor hold steadier when changing velo
    public Shooter(HardwareMap hardwareMap){

        shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter1.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        shooter2.setDirection((DcMotorSimple.Direction.FORWARD));
        shooter2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        //shooter1.setVelocityPIDFCoefficients(P, I, D, F);
        //shooter2.setVelocityPIDFCoefficients(P, I, D, F);



    }
    //tPs = ticks per sec
    public void shoot(double tPs){

        targetVelo = tPs;
        shooter1.setVelocity(tPs);
        shooter2.setVelocity(tPs);


    }
    public void stop(){

        shoot(0);

    }

    public boolean motorCheck (DcMotorEx motor){

        return Math.abs(motor.getVelocity() - targetVelo) < SPEED_TOLERANCE;

    }
    public boolean isAtSpeed(){

        return targetVelo > 0 && motorCheck(shooter1) && motorCheck(shooter2);


    }
    public void addTelemetry(Telemetry t) {
        t.addData("Shooter target", "%.0f", targetVelo);
        t.addData("Shooter1 velocity", "%.0f", shooter1.getVelocity());
        t.addData("Shooter2 velocity", "%.0f", shooter2.getVelocity());
        t.addData("At speed", isAtSpeed());
    }

}
