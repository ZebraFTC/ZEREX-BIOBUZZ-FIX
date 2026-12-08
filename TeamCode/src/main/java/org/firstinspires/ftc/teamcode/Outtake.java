package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorEx;

public class Outtake {
    DcMotorEx Shooter;
    public Outtake(DcMotorEx Shooter){
        this.Shooter=Shooter;
        Shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
    }
    public void shoot(double power){
        Shooter.setVelocity(power);
    }
    public void stop(){
        Shooter.setPower(0.0);
    }
}