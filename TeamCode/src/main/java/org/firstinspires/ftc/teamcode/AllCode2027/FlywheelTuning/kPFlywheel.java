package org.firstinspires.ftc.teamcode.AllCode2027.FlywheelTuning;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.AllCode2027.TeleOp.HwMap;


@TeleOp

@Disabled
public class kPFlywheel extends OpMode {
    Flywheel flywheel = new Flywheel();

    public double kS = 0.108;

    public static double kV = 0.000181;//0.000155
    public double goalRPM = 1200;

    public double kP = 0.00209;

    double[] increments = {0.000001,0.00001,0.0001,0.001,0.01,0.1,1,10};

    int incrementsIdx = 4;

    HwMap hwMap = new HwMap();


      double NOMINAL_VOLTAGE = 13.0;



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
            goalRPM = 1500;
        }
        else if(gamepad1.b){

            goalRPM = 2000;
        }
        else{
            goalRPM = 1200;
        }

        double currentStep = increments[incrementsIdx];

        if(gamepad1.dpadUpWasPressed()){ kP += currentStep;}
        if(gamepad1.dpadDownWasPressed()){ kP -= currentStep;}
        double currentVoltage = hwMap.voltageSensor.getVoltage();




        double feedforward = (kV * goalRPM )+ kS;
        double error = goalRPM- flywheel.getRPM();
        double feedback = error * kP;

        double finalPower = feedforward+feedback;

        double finalCompensatedPower = finalPower* (hwMap.NOMINAL_VOLTAGE / currentVoltage);

        flywheel.setMotorPower(finalCompensatedPower);

        telemetry.addData("Step","%.6f",currentStep);
        telemetry.addData("kP","%.6f",kP);
        telemetry.addData("RPM",flywheel.getRPM());
        telemetry.addData("Error",error);
        telemetry.addData("Tick Per Sec",flywheel.getTicksPerSec());
    }

}
