package org.firstinspires.ftc.teamcode.pedro.Turret;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.TeleOp.HwMap;
import org.firstinspires.ftc.teamcode.pedro.TuningStuff.Constants;


@TeleOp
public class AutoAimTest extends OpMode {

    public GoBildaPinpointDriver pinpoint = null;
    HwMap hwMap = new HwMap();
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();


    double currentHeading = 0;




    double hiveX = 59;
    double hiveY = 52;
    double startX = 56;
    double startY = 8;
    double startHeading = 180;


    double calculatedAngle;

    double turretRatio = 2;  // FIX IDK THE TURRET GEAR RATIO
    double minAngle = -90;
    double maxAngle = 90;
    int encoderDirection = 1; // -1 if turret angle reads backwards
    int servoDirection = 1; // -1 if turret runs away from the hive

    // tuning
    double kP = 0.000253;
    double kD = 0;
    double kS = 0.06;
    double tolerance = 100;  // 1 degree of target is accepted, prolly increase ts later
    double curPositionTurret = 0;

    private final Pose startPose = p.of(59,8,270);

//    public double FindAngle(){
//        follower.update();
//        double dx = hiveX - currentX;
//        double dy = hiveY - currentY;
//        calculatedAngle = Math.atan2(dy, dx);
//        double heading = Math.toDegrees(robotpose.heading());
//        double turnAngle = AngleUnit.normalizeDegrees(calculatedAngle - heading);
//        return turnAngle;
//    }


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
        double dx = hiveX - currentX;
        double dy = hiveY - currentY;
        calculatedAngle = Math.toDegrees(Math.atan2(dy, dx));
        double heading = Math.toDegrees(robotpose.heading());
        double TurretStartingAngle = heading + 180;
       double turnAngle = AngleUnit.normalizeDegrees(calculatedAngle - TurretStartingAngle);


        double TicksPerDegree = 16834/360.0;
        double curPos = hwMap.intakeMain2.getCurrentPosition();

        double TargetTicks = TicksPerDegree  * turnAngle;

        double error = TargetTicks - curPos;
        double feedback = error * kP;

        if(Math.abs(error) > tolerance) {
            hwMap.turretservo1.setPower(feedback);
            hwMap.turretservo2.setPower(feedback);
        }
        else {
            hwMap.turretservo1.setPower(0);
            hwMap.turretservo2.setPower(0);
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
