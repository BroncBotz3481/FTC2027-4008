package org.firstinspires.ftc.teamcode.pedro.TeleOp;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.TuningStuff.Constants;

@TeleOp(group = "TeleOp")


public class TeleOp_LM2 extends OpMode {

    HwMap hwMap = new HwMap();
    private Follower follower;

    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor NectarShooter = null;
    private double kS = 0.05, kV = 0.000149, kP = 0.0025;






    @Override
    public void init() {

        follower = Constants.create(hardwareMap);
        hwMap.Map(hardwareMap);




//        hwMap.gatePollen.setPosition(hwMap.gatePollenOpenPos);
//        hwMap.gateNectar.setPosition(hwMap.gateNectarOpenPos);
//        hwMap.turretservo1.setPosition(hwMap.turretServo1InspectionPos);
//        hwMap.turretservo2.setPosition(hwMap.turretServo2InspectionPos);
//        hwMap.flowerIntake.setPosition(hwMap.flowerIntakeInspectionPos);
////        hwMap.HoodNectar.setPosition(hwMap.NectarHoodDefaultPose);
////        hwMap.HoodPollen.setPosition(hwMap.PollenHoodDefaultPose);
//        NectarShooter = hardwareMap.get(DcMotorEx.class, "NectarShooter");
//        hwMap.HoodPollen.setPosition(hwMap.PollenHoodIncrementPose);
//        hwMap.HoodNectar.setPosition(hwMap.NectarHoodIncrementPose);

    }

    public void setmotorRpm(double targetRpm) {
        double error = targetRpm - hwMap.PollenShooterRight.getVelocity();
        double ff = (kV * targetRpm) + kS;
        double fb = error * kP;
        double power = ff + fb;
        hwMap.PollenShooterRight.setPower(power);
        hwMap.PollenShooterLeft.setPower(power);



    }







    @Override
    public void loop() {


        //--------Intake------------


        if (gamepad1.right_trigger > 0.2) {
            hwMap.intakeMain1.setPower(hwMap.intakePower);
            hwMap.intakeMain2.setPower(hwMap.intakePower);

        } else if (gamepad1.left_trigger > 0.2) {
            hwMap.intakeMain1.setPower(hwMap.intakeSpitPower);
            hwMap.intakeMain2.setPower(hwMap.intakeSpitPower);
        } else {
            hwMap.intakeMain1.setPower(hwMap.intakePowerZero);
            hwMap.intakeMain2.setPower(hwMap.intakePowerZero);
        }

        if (gamepad1.right_bumper) {
            hwMap.gatePollen.setPosition(hwMap.gatePollenOpenPos);
        }
        if (gamepad1.left_bumper) {
            hwMap.gatePollen.setPosition(hwMap.gatePollenClosePos);
        }
        if (gamepad1.dpad_up) {
            hwMap.HoodPollen.setPosition(0.665);
        }
        if (gamepad1.dpad_down) {
            hwMap.HoodPollen.setPosition(.69);
        }

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad2.left_stick_y,
                -gamepad2.left_stick_x,
                -gamepad2.right_stick_x,
                follower.pose().heading()
        );
        ManualDrive.driveOrHold(follower, powers);
        follower.update();


        //----------TurretServo----------

//        if (gamepad1.left_bumper) {
//            hwMap.turretservo1.setPosition(hwMap.turretServo1DefaultPos);
//            hwMap.turretservo2.setPosition(hwMap.turretServo2DefaultPos);
//
//        }
//        if(gamepad1.right_bumper){
//            hwMap.turretservo1.setPosition(hwMap.turretServo1InspectionPos);
//            hwMap.turretservo2.setPosition(hwMap.turretServo2InspectionPos);
//        }
        //-------------Gate----------

//        if (gamepad2.left_bumper) {
//            hwMap.gatePollen.setPosition(hwMap.gatePollenOpenPos);
//        }
//        else if (gamepad2.right_bumper) {
//            hwMap.gatePollen.setPosition(hwMap.gatePollenClosePos);
//        }


        //----------Shooter----------
        if (gamepad1.b) {
            setmotorRpm(1250);
        } else {
            hwMap.PollenShooterLeft.setPower(0.0);
            hwMap.PollenShooterRight.setPower(0);
        }

        double curVelocityPollen = hwMap.PollenShooterLeft.getVelocity();

        telemetry.addData("Left Velocity", hwMap.PollenShooterLeft.getVelocity());
        telemetry.addData("Right Velocity", hwMap.PollenShooterRight.getVelocity());
        telemetry.addData("Shooter Power", hwMap.PollenShooterLeft.getPower());
        telemetry.update();


    }

}