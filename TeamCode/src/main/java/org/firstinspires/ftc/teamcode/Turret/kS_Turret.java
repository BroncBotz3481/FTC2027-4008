package org.firstinspires.ftc.teamcode.Turret;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.TeleOp.HwMap;


@TeleOp(name = "kS_Turret", group= "Turret")
public class kS_Turret extends OpMode {
    HwMap hwMap = new HwMap();

    public double kS = 0.06;

    double[] increments = {0.000001,0.00001,0.0001,0.001,0.01,0.1,1,10};

    int incrementsIdx = 4;

    @Override
    public void init(){
       hwMap.Map(hardwareMap);


    }

    @Override
    public void loop(){
        if(gamepad1.dpadRightWasPressed() && incrementsIdx <4){
            incrementsIdx++;
        }
        if(gamepad1.dpadLeftWasPressed() && incrementsIdx >0 ){
            incrementsIdx--;
        }

        double currentStep = increments[incrementsIdx];

        if(gamepad1.dpadUpWasPressed()){ kS += currentStep;}
        if(gamepad1.dpadDownWasPressed()){ kS -= currentStep;}

        hwMap.turretservo1.setPower(kS);
        hwMap.turretservo2.setPower(kS);

        telemetry.addData("Step","%.6f",currentStep);
        telemetry.addData("kS","%.6f",kS);
        telemetry.addData("Position",hwMap.intakeMain2.getCurrentPosition());
       // telemetry.addData("Tick Per Sec",flywheel.getTicksPerSec());
    }



}
