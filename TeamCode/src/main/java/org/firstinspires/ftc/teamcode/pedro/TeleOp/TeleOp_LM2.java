package org.firstinspires.ftc.teamcode.pedro.TeleOp;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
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
    private double kS = 0.05, kV = 0.000151, kP = 0.0025;

    double hiveX = 56.14;
    double hiveY = 59.47;

    double TargetVelocityRegression = 0;

    double TargetVelocity = 1250;

    double curX = 0;
    double curY = 0;
    private final PoseFactory p = PoseFactory.degrees();

    private final Pose startPose = p.of(59, 8, 90);
    private final Pose resetPose = p.of(132.5, 8.2, 180);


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


    }


    @Override
    public void loop() {

        follower.update();
        Pose robotPose = follower.pose();

        double x = robotPose.x();
        double y = robotPose.y();

        //gamepad1



        if (gamepad1.right_trigger > 0.2) {
            hwMap.intakeMain1.setPower(hwMap.intakePower);
            hwMap.intakeMain2.setPower(hwMap.intakePower);
        } else if (gamepad1.left_trigger > 0.2) {
            hwMap.intakeMain1.setPower(hwMap.intakeSpitPower);
            hwMap.intakeMain2.setPower(hwMap.intakeSpitPower);
        } else {
            hwMap.intakeMain1.setPower(0);
            hwMap.intakeMain2.setPower(0);
        }
        if (gamepad1.left_bumper) {
            hwMap.flowerIntake.setPosition(hwMap.flowerIntakeIntakingPos);
        } else if (gamepad1.right_bumper) {
            hwMap.flowerIntake.setPosition(hwMap.flowerIntakeBasePos);
        } else if (gamepad1.dpad_up) {
            hwMap.flowerIntake.setPosition(hwMap.flowerIntakeInspectionPos);
        }

        if (gamepad1.y) {
            follower.setPose(resetPose);
        }

        //gamepad 2


        if (gamepad2.right_bumper) {
            hwMap.gatePollen.setPosition(hwMap.gatePollenOpenPos);
        }

        if (gamepad2.left_bumper) {
            hwMap.gatePollen.setPosition(hwMap.gatePollenClosePos);
        }

        if (gamepad2.dpad_up) {
            hwMap.HoodPollen.setPosition(0.9);
        }

        if (gamepad2.dpad_down) {
            hwMap.HoodPollen.setPosition(1);
        }

//        double distance = Math.hypot(hiveX - x, hiveY - y);
//
//        TargetVelocity = distance * 3.46439 + 1050.95012;
//

        double currentVelocity = hwMap.PollenShooterRight.getVelocity();
        double error = TargetVelocity - currentVelocity;
        double ff = (kV * TargetVelocity) + kS;
        double fb = error * kP;
        double power = ff + fb;


        if (gamepad2.b) {
            hwMap.PollenShooterLeft.setPower(power);
            hwMap.PollenShooterRight.setPower(power);

        } else {
            hwMap.PollenShooterRight.setPower(0);
            hwMap.PollenShooterLeft.setPower(0);
        }

        DrivePowers powers = ManualDrive.fieldCentric(
                gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading()
        );
        follower.manual(powers);
        follower.update();


        telemetry.addData("X", x);
        telemetry.addData("Y", y);
        telemetry.addData("Left Velocity", hwMap.PollenShooterLeft.getVelocity());
        //   telemetry.addData("Right Velocity", currentVelocity);
        telemetry.addData("Target Velocity", TargetVelocity);
        //  telemetry.addData("Shooter Power", power);
        // telemetry.addData("Distance", distance);
        telemetry.update();

//        double axial = -gamepad1.left_stick_y;
//        double lateral = gamepad1.left_stick_x;
//        double yaw = gamepad1.right_stick_x;
//
//        double frontLeftPower = axial + lateral + yaw;
//        double frontRightPower = axial - lateral - yaw;
//        double backLeftPower = axial - lateral + yaw;
//        double backRightPower = axial + lateral - yaw;
//
//        double max = Math.max(
//                Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
//                Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))
//        );
//
//        if (max > 1.0) {
//            frontLeftPower /= max;
//            frontRightPower /= max;
//            backLeftPower /= max;
//            backRightPower /= max;
//        }
//
//        hwMap.DriveLeftFront.setPower(frontLeftPower);
//        hwMap.DriveRightFront.setPower(frontRightPower);
//        hwMap.DriveLeftBack.setPower(backLeftPower);
//        hwMap.DriveRightBack.setPower(backRightPower);
//        }


    }
}
