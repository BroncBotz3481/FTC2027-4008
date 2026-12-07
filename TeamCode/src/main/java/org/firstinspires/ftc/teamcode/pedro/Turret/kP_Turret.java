package org.firstinspires.ftc.teamcode.pedro.Turret;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.pedro.TeleOp.HwMap;


@TeleOp
public class kP_Turret extends OpMode {

    HwMap hwMap = new HwMap();



    public double TargetPosition = 2000;
    boolean isOn = true;

    public double kP = 0.000253;
    public double kS = 0.06;
    //0.000058

double[] increments = {0.000001,0.00001,0.0001,0.001,0.01,0.1,1,10};

    int incrementsIdx = 4;

    @Override
    public void init(){
        hwMap.Map(hardwareMap);
        hwMap.intakeMain2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
       // turret.init(hardwareMap);
    }

    @Override
    public void loop(){
        if(gamepad1.dpadRightWasPressed() && incrementsIdx <4){
            incrementsIdx++;
        }
        if(gamepad1.dpadLeftWasPressed() && incrementsIdx >0 ){
            incrementsIdx--;
        }

        if(gamepad1.a){
            TargetPosition = 1200;
        }
        else if(gamepad1.b){

            TargetPosition = 2500;
        }

        double currentStep = increments[incrementsIdx];

        if(gamepad1.dpadUpWasPressed()){ kP += currentStep;}
        if(gamepad1.dpadDownWasPressed()){ kP -= currentStep;}




             double error = TargetPosition - hwMap.intakeMain2.getCurrentPosition();
             double feedforward = kS;
             double feedback = error * kP;

             hwMap.turretservo1.setPower(feedback);
             hwMap.turretservo2.setPower(feedback);




        telemetry.addData("Step","%.6f",currentStep);
        telemetry.addData("kP","%.6f",kP);
        telemetry.addData("Position",hwMap.intakeMain2.getCurrentPosition());
        telemetry.addData("Error",error);
    }
}
