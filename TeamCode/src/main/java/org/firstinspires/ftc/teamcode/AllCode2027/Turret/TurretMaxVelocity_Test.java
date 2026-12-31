
package org.firstinspires.ftc.teamcode.AllCode2027.Turret;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.AllCode2027.TeleOp.HwMap;


@TeleOp
public class TurretMaxVelocity_Test extends OpMode {

    HwMap hwMap = new HwMap();

    public double Target = 1500;

    public double calculatedAngle = 0;



    @Override
    public void init() {
        hwMap.Map(hardwareMap);
    }

    @Override
    public void loop() {

        double Velocity = hwMap.intakeMain2.getVelocity();
        if(gamepad1.a){
            hwMap.turretservo1.setPower(0.6);
            hwMap.turretservo2.setPower(0.6);
        }
        else if(gamepad1.b){
            hwMap.turretservo1.setPower(0.7);
            hwMap.turretservo2.setPower(0.7);

        }
        else if(gamepad1.x){
            hwMap.turretservo1.setPower(0.5);
            hwMap.turretservo2.setPower(0.5);
        }
        else if(gamepad1.y){
            hwMap.turretservo1.setPower(-0.5);
            hwMap.turretservo2.setPower(-0.5);
        }
        else if(gamepad1.dpad_down){
            hwMap.turretservo1.setPower(0.8);
            hwMap.turretservo2.setPower(0.8);
        }
        else if(gamepad1.dpad_up){
            hwMap.turretservo1.setPower(0.9);
            hwMap.turretservo2.setPower(0.9);
        }
        else{
            hwMap.turretservo1.setPower(0);
            hwMap.turretservo2.setPower(0);

        }

        telemetry.addData("Current Velocity", "%.2f V", Velocity);


    }

}

