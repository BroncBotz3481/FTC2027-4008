package org.firstinspires.ftc.teamcode.Turret;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.TeleOp.HwMap;


@TeleOp(name = "kD_Turret", group= "Turret")
public class kD_Turret extends OpMode {

    HwMap hwMap = new HwMap();

    private ElapsedTime timer = new ElapsedTime();
    double lastError = 0;
    double intergralSum;



    public double TargetPosition;

    public double kP = 0.000173;
    public double kD = 0.000013;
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
            TargetPosition = 00;
        }
        else if(gamepad1.b){

         TargetPosition = 4000;;
        }

        double currentStep = increments[incrementsIdx];

        if(gamepad1.dpadUpWasPressed()){ kD += currentStep;}
        if(gamepad1.dpadDownWasPressed()){ kD -= currentStep;}


        hwMap.intakeMain1.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);




        double error = TargetPosition - hwMap.intakeMain2.getCurrentPosition();
        intergralSum += error * timer.seconds();
       // double feedforward =  kS;

        double feedback = error * kP;
        double derivative = (error - lastError)/timer.seconds();
        double dterm = kD*derivative;

        lastError = error;
        timer.reset();

        double power= Range.clip(feedback+dterm,-1,1);
        hwMap.turretservo1.setPower(feedback+dterm);
        hwMap.turretservo2.setPower(feedback+dterm);

        telemetry.addData("Step","%.6f",currentStep);
        telemetry.addData("kP","%.6f",kD);
        telemetry.addData("Position",hwMap.intakeMain2.getCurrentPosition());
        telemetry.addData("Error",error);
    }
}
