package org.firstinspires.ftc.teamcode.Turret;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.TeleOp.HwMap;


@TeleOp(name = "kA_Turret", group= "Turret")
public class kA_Turret extends OpMode {

    HwMap hwMap = new HwMap();

    private ElapsedTime timer = new ElapsedTime();
    double lastError;
    double intergralSum;



    public double TargetPosition = 2000;

    public double kP = 0.000280;
    public double kI = 0;
    public double kV = 0.000025;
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

        if(gamepad1.dpadUpWasPressed()){ kI += currentStep;}
        if(gamepad1.dpadDownWasPressed()){ kI -= currentStep;}








        double error = TargetPosition - hwMap.intakeMain2.getCurrentPosition();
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
        telemetry.addData("Position",hwMap.intakeMain2.getCurrentPosition());
        telemetry.addData("Error",error);
    }
}
