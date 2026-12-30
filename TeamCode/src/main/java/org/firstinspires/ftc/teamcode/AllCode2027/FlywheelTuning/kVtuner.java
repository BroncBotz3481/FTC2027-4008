package org.firstinspires.ftc.teamcode.AllCode2027.FlywheelTuning;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.AllCode2027.TeleOp.HwMap;


@TeleOp
@Disabled
public class kVtuner extends OpMode {
    Flywheel flywheel = new Flywheel();

    public double kS = 0.108;

    public static double kV = 0;
    public double goalRPM = 2400;

    double[] increments = {0.000001,0.00001,0.0001,0.001,0.01,0.1,1,10};

    int incrementsIdx = 4;

    HwMap hwMap = new HwMap();


    @Override
    public void init(){
        flywheel.init(hardwareMap);
        hwMap.Map(hardwareMap);

    }
    @Override
    public void loop(){
        hwMap.Map(hardwareMap);
        if(gamepad1.dpadRightWasPressed() && incrementsIdx <4){
            incrementsIdx++;
        }
        if(gamepad1.dpadLeftWasPressed() && incrementsIdx >0 ){
            incrementsIdx--;
        }

        if(gamepad1.a){
            goalRPM = 2400;
        }
        else if(gamepad1.b){

            goalRPM = 2000;
        }

        double currentStep = increments[incrementsIdx];

        if(gamepad1.dpadUpWasPressed()){ kV += currentStep;}
        if(gamepad1.dpadDownWasPressed()){ kV -= currentStep;}

        double currentVoltage = hwMap.voltageSensor.getVoltage();

        double power = (kV * goalRPM )+ kS;

        double compensatedPower =  power * (hwMap.NOMINAL_VOLTAGE / currentVoltage);

        flywheel.setMotorPower(compensatedPower);

        telemetry.addData("Step","%.6f",currentStep);
        telemetry.addData("kV","%.6f",kV);
        telemetry.addData("RPM",flywheel.getRPM());
    }



}
