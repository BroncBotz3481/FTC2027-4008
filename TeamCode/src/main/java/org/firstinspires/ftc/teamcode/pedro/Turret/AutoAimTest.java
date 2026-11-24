//package org.firstinspires.ftc.teamcode.pedro.Turret;
//
//import com.pedropathing.api.PoseFactory;
//import com.pedropathing.drivetrain.DrivePowers;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.follower.ManualDrive;
//import com.pedropathing.math.Pose;
//import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
//import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.robotcore.hardware.IMU;
//import com.qualcomm.robotcore.util.ElapsedTime;
//
//import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
//import org.firstinspires.ftc.teamcode.pedro.TeleOp.HwMap;
//import org.firstinspires.ftc.teamcode.pedro.TuningStuff.Constants;
//@TeleOp
//public class AutoAimTest extends OpMode {
//
//    public GoBildaPinpointDriver pinpoint = null;
//    HwMap hwMap = new HwMap();
//    private Follower follower;
//    private final PoseFactory p = PoseFactory.degrees();
//
//    // TODO: get these from the field drawings
//    double currentX = follower.pose().x();
//    double currentY = follower.pose().y();
//
//
//    double hiveX = 59;
//    double hiveY = 52;
//    double startX = 56;
//    double startY = 8;
//    double startHeading = 180;
//
//
//    double calculatedAngle;
//
//
//    double turretRatio = 2;  // FIX IDK THE TURRET GEAR RATIO
//    double minAngle = -90;
//    double maxAngle = 90;
//    int encoderDirection = 1; // -1 if turret angle reads backwards
//    int servoDirection = 1; // -1 if turret runs away from the hive
//
//    // tuning
//    double kP = 0.000253;
//    double kD = 0;
//    double kS = 0.06;
//    double tolerance = 1.0;  // 1 degree of target is accepted, prolly increase ts later
//    double curPositionTurret = 0;
//
//    private final Pose startPose = p.of(56,8,180);
//
//
//    @Override
//    public void init() {
//        follower = Constants.create(hardwareMap);
//        follower.setPose(startPose);
//
//    }
//    @Override
//    public void loop() {
//
//        follower.update();
//        Pose robotPose = follower.pose();
//
//
////        if(FindAngle()> 0){
////            hwMap.turretservo1.setPower(0.5);
////            hwMap.turretservo2.setPower(0.5);
////        }
////        else if(FindAngle() < 0){
////            hwMap.turretservo1.setPower(-0.5);
////            hwMap.turretservo2.setPower(-0.5);
////        }
//
//
//        telemetry.addData("Robot X", robotPose.x());
//        telemetry.addData("Robot Y", robotPose.y());
//        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
//        telemetry.addData("Angle From Hive",".%6f",FindAngle());
//        // Math.toDegrees() is a built-in java method
//    }
//
//    public double FindAngle(){
//        follower.update();
//        double dx = hiveX - currentX;
//        double dy = hiveY - currentY;
//        calculatedAngle = Math.atan2(dy, dx);
//        double heading = Math.toDegrees(follower.pose().heading());
//        double turnAngle = AngleUnit.normalizeDegrees(calculatedAngle - heading);
//        return turnAngle;
//    }
//
//
//
//}
