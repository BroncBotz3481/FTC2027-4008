package org.firstinspires.ftc.teamcode.pedro.Turret;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.TeleOp.HwMap;


@TeleOp(name="Tsundere_Test", group="OpMode")

public class BoreBoyTest extends OpMode {


    public DcMotorEx tsundere;
    public CRServo bankai;
    HwMap hwMap = new HwMap();
//public double currentPose;

    public double Target = 1500;

    public double calculatedAngle = 0;

    @Override
    public void init() {
        hwMap.Map(hardwareMap);
//        tsundere = hardwareMap.get(DcMotorEx.class, "dummy");
//        bankai = hardwareMap.get(CRServo.class, "bankai");

//        tsundere.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
//        tsundere.setDirection(CRServo.Direction.REVERSE);


    }

    @Override
    public void loop() {

        double currentPose = hwMap.intakeMain2.getCurrentPosition();
        if(gamepad1.a){
            hwMap.turretservo2.setPower(0.5);
        }
        else if(gamepad1.b){
            hwMap.turretservo1.setPower(0.5);
        }
        else if(gamepad1.x){
            hwMap.turretservo1.setPower(0.5);
            hwMap.turretservo2.setPower(0.5);
        }
        else if(gamepad1.y){
            hwMap.turretservo1.setPower(-0.5);
            hwMap.turretservo2.setPower(-0.5);
        }
        else{
            hwMap.turretservo1.setPower(0);
            hwMap.turretservo2.setPower(0);

        }

        telemetry.addData("Current Position ", "%.2f V", currentPose);


    }

}
