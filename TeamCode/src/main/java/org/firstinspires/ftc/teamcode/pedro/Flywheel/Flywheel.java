package org.firstinspires.ftc.teamcode.pedro.Flywheel;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.TeleOp.HwMap;


public class Flywheel  {


    private DcMotorEx PollenShooterL, PollenShooterR;


    private double encoderCPM = 28;


    private double gearRatio = 1;


    private double kS = 0.05, kV = 0.000142, kP = 0.0025;


    public void init(HardwareMap hwMap) {
          PollenShooterR = hwMap.get(DcMotorEx.class,"PR");
        PollenShooterL = hwMap.get(DcMotorEx.class, "PL");

         PollenShooterR.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        PollenShooterL.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // PollenShooter.setDirection(DcMotor.Direction.FORWARD);
        PollenShooterR.setDirection(DcMotor.Direction.FORWARD);
        PollenShooterL.setDirection(DcMotorSimple.Direction.REVERSE);


    }



    public void setMotorPower(double power) {
       PollenShooterL.setPower(power);
        PollenShooterR.setPower(power);

    }

    public void stopMotors() {
        PollenShooterL.setPower(0);
        PollenShooterR.setPower(0);
    }

    public void setmotorRpm(double targetRpm) {
        double error = targetRpm - getTicksPerSec();
        double ff = (kV * targetRpm) + kS;
        double fb = error * kP;
        double power = ff + fb;
        setMotorPower(power);



    }



    public double getTicksPerSec() {
        return PollenShooterR.getVelocity();

    }

    public double getRPM() {
        return ((getTicksPerSec() / encoderCPM) * 60) / gearRatio;

    }



}

