package org.firstinspires.ftc.teamcode.pedro.Turret;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.TeleOp.HwMap;
import org.firstinspires.ftc.teamcode.pedro.TuningStuff.Constants;


@TeleOp
public class AutoAimTest extends OpMode {

    public GoBildaPinpointDriver pinpoint = null;
    HwMap hwMap = new HwMap();
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();


    double currentHeading = 0;

    private double kS = 0.05, kV = 0.000151, kP = 0.0025;



    double TargetVelocityRegression = 0;

    double TargetVelocity = 1250;




    double hiveX = 59;
    double hiveY = 52;


    double otherHiveX = 57.62;
    double otherHiveY = 95.45;


    double startX = 56;
    double startY = 8;
    double startHeading = 180;


    double calculatedAngle;

    // tuning
    double kPTurret = 0.000253;
    double kD = 0;
    double tolerance = 100;
    double curPositionTurret = 0;

    private final Pose startPose = p.of(59,8,270);

    private final Pose resetPose = p.of(132.5,8.2,180);



    @Override
    public void init() {
        hwMap.Map(hardwareMap);
        follower = Constants.create(hardwareMap);
        follower.update();
        follower.setPose(startPose);
        hwMap.intakeMain2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
       hwMap.intakeMain2.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
    }


    @Override
    public void loop() {





        follower.update();
        Pose robotpose = follower.pose();
        double currentX = robotpose.x();
        double currentY = robotpose.y();
        if(currentY < 72){
            hiveX = 57.62;
            hiveY = 95.45;
        }
        else if (currentY > 72) {
            hiveX = 59;
            hiveY = 52;
        }
        double dx = hiveX - currentX;
        double dy = hiveY - currentY;
        calculatedAngle = Math.toDegrees(Math.atan2(dy, dx));
        double heading = Math.toDegrees(robotpose.heading());
        double TurretStartingAngle = heading + 180;
       double turnAngle = AngleUnit.normalizeDegrees(calculatedAngle - TurretStartingAngle);


        double TicksPerDegree = 16834/360.0;
        double curPos = hwMap.intakeMain2.getCurrentPosition();

        double TargetTicks = TicksPerDegree  * turnAngle;

        double errorTurret = TargetTicks - curPos;
        double feedback = errorTurret * kPTurret;

        if(Math.abs(errorTurret) > tolerance) {
            hwMap.turretservo1.setPower(feedback);
            hwMap.turretservo2.setPower(feedback);
        }
        else {
            hwMap.turretservo1.setPower(0);
            hwMap.turretservo2.setPower(0);
        }


//        if(gamepad2.a){
//            hwMap.intakeMain1.setPower(hwMap.intakePower);
//            hwMap.intakeMain2.setPower(hwMap.intakePower);
//        }
//        else {
//            hwMap.intakeMain1.setPower(hwMap.intakePowerZero);
//            hwMap.intakeMain2.setPower(hwMap.intakePowerZero);
//        }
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


        if (gamepad1.dpad_right){
            hwMap.flowerIntake.setPosition(hwMap.flowerIntakeIntakingPos);
        } else if (gamepad1.dpad_up) {
            hwMap.flowerIntake.setPosition(hwMap.flowerIntakeBasePos);
        } else if (gamepad1.dpad_left) {
            hwMap.flowerIntake.setPosition(hwMap.flowerIntakeInspectionPos);
        }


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
        double fb = error * kPTurret;
        double power =  ff + fb;


        if (gamepad2.b) {
            hwMap.PollenShooterLeft.setPower(power);
            hwMap.PollenShooterRight.setPower(power);

        } else {
            hwMap.PollenShooterRight.setPower(0);
            hwMap.PollenShooterLeft.setPower(0);
        }





        double max;

        double axial   = -gamepad1.left_stick_y;
        double lateral =  gamepad1.left_stick_x;
        double yaw     =  gamepad1.right_stick_x;

        double frontLeftPower  = axial + lateral + yaw;
        double frontRightPower = axial - lateral - yaw;
        double backLeftPower   = axial - lateral + yaw;
        double backRightPower  = axial + lateral - yaw;

        max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
        max = Math.max(max, Math.abs(backLeftPower));
        max = Math.max(max, Math.abs(backRightPower));

        if (max > 1.0) {
            frontLeftPower  /= max;
            frontRightPower /= max;
            backLeftPower   /= max;
            backRightPower  /= max;
        }

        hwMap.DriveLeftFront.setPower(frontLeftPower);
        hwMap.DriveRightFront.setPower(frontRightPower);
        hwMap.DriveLeftBack.setPower(backLeftPower);
        hwMap.DriveRightBack.setPower(backRightPower);





        telemetry.addData("Robot X", robotpose.x());
        telemetry.addData("Robot Y", robotpose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotpose.heading()));
        telemetry.addData(" Turret Angle ",".%6f", turnAngle);
        telemetry.addData("targetTics",".%6f", TargetTicks);
        telemetry.addData("CalculatedAngle",".%6f", calculatedAngle);
        telemetry.addData("Encoder Current Position",".6%f",curPos);
        telemetry.addData(" Feedback ",".6%f",feedback);


    }

}
