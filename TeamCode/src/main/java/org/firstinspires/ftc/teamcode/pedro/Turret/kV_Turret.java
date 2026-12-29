package org.firstinspires.ftc.teamcode.pedro.Turret;

import com.pedropathing.math.Velocity;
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



    public double TargetVelocity = 0;

    public double kP = 0.000280;
    public double kI = 0;
    public double kD = 0;
    public double kS = 0.06;

    double maxTickPerSecond = 8851.42857143;


    public double mathpt1 = (1/kS);

    double kV = mathpt1/maxTickPerSecond;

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
        if(gamepad2.dpadRightWasPressed() && incrementsIdx <4){
            incrementsIdx++;
        }
        if(gamepad2.dpadLeftWasPressed() && incrementsIdx >0 ){
            incrementsIdx--;
        }

        if(gamepad2.right_bumper){
            TargetVelocity = 6000;
        }
        else if(gamepad2.a){
            TargetVelocity = 7000;
        }
        else if(gamepad2.b){

            TargetVelocity = 8000;
        }
        else if(gamepad2.x){

            TargetVelocity = 9000;
        }
        else if(gamepad2.y){

            TargetVelocity = 10000;
        }

        double currentStep = increments[incrementsIdx];

        if(gamepad2.dpadUpWasPressed()){ kV += currentStep;}
        if(gamepad2.dpadDownWasPressed()){ kV -= currentStep;}








        double error = TargetVelocity - hwMap.intakeMain2.getVelocity();
        intergralSum += error * timer.seconds();

        double velocityTerm = kV * TargetVelocity;
        double staticTerm =  kS*Math.signum(TargetVelocity);

        double feedback = (error * kP);

        timer.reset();

        hwMap.turretservo1.setPower(velocityTerm + staticTerm);

        hwMap.turretservo2.setPower(velocityTerm + staticTerm );

        telemetry.addData("Step","%.6f",currentStep);
        telemetry.addData("kV","%.6f",kV);
        telemetry.addData("TargetVelocity","%.6f",TargetVelocity);
        telemetry.addData("Position",hwMap.intakeMain2.getVelocity());
        telemetry.addData("Error",error);
    }
}
