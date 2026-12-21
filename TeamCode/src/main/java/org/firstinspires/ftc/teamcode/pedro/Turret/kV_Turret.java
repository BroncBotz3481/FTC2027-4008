package org.firstinspires.ftc.teamcode.pedro.Turret;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.TeleOp.HwMap;


@TeleOp
public class kV_Turret extends OpMode {

    HwMap hwMap = new HwMap();

    private ElapsedTime timer = new ElapsedTime();
    double lastError;
    double intergralSum;



    public double TargetVelocity = 1000;

    public double kP = 0.000280;
    public double kI = 0;
    public double kD = 0;
    public double kS = 0.06;

    double maxTickPerSecond = 8851.42857143;


    public double kV = (1/kS)/maxTickPerSecond;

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
            TargetVelocity = 1250;
        }
        else if(gamepad1.b){

            TargetVelocity = 1500;
        }

        double currentStep = increments[incrementsIdx];

        if(gamepad1.dpadUpWasPressed()){ kV += currentStep;}
        if(gamepad1.dpadDownWasPressed()){ kV -= currentStep;}








        double error = TargetVelocity - hwMap.intakeMain2.getVelocity();
        intergralSum += error * timer.seconds();
        double feedforward =  kS;

        double feedback = (error * kP);
        double derivative = (error - lastError)/timer.seconds();
        double lastError = error;
        timer.reset();

        hwMap.turretservo1.setPower(-feedback -intergralSum*kI);
        hwMap.turretservo2.setPower(-feedback-intergralSum*kI);

        telemetry.addData("Step","%.6f",currentStep);
        telemetry.addData("kP","%.6f",kI);
        telemetry.addData("Position",hwMap.intakeMain2.getVelocity());
        telemetry.addData("Error",error);
    }
}
