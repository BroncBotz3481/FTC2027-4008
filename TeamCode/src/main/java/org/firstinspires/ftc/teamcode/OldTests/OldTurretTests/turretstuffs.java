//package org.firstinspires.ftc.teamcode.pedro.OldTests.OldTurretTests;
//
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.robotcore.util.ElapsedTime;
//import com.qualcomm.robotcore.util.Range;
//
//import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
//import org.firstinspires.ftc.teamcode.pedro.TeleOp.HwMap;
//
//@TeleOp(name = "turrettuffs")
//public class turretstuffs extends LinearOpMode {
//
//    HwMap hwMap = new HwMap();
//
//    // hive position on the field (inches), same coordinates as the start pose
//    // TODO: get these from the field drawings
//    double hiveX = 0;
//    double hiveY = 0;
//
//    // start
//    double startX = 72;
//    double startY = 72;
//    double startHeading = 90;
//
//
//    double turretRatio = 0.8;  // FIX IDK THE TURRET GEAR RATIO
//    double minAngle = -90;
//    double maxAngle = 90;
//
//    // flip these to -1 if something goes the wrong way
//    int encoderDirection = 1; // -1 if turret angle reads backwards
//    int servoDirection = 1; // -1 if turret runs away from the hive
//
//    // tuning
//    double kP = 0.001;
//    double kD = 0.0005;
//    double kS = 0.03;
//    double tolerance = 1.0;  // 1 degree of target is accepted, prolly increase ts later
//    double encoderZero = 0;
//
//    @Override
//    public void runOpMode() {
//        hwMap.Map(hardwareMap);
//
//        sleep(300);
//
//        // turret needs to be centered btw
//        encoderZero = hwMap.intakeMain2.getCurrentPosition();
//        hwMap.pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, startX, startY, AngleUnit.DEGREES, startHeading));
//
//        double ticksPerDegree = 8192 / turretRatio / 360.0;
//        double lastTurretAngle = 0;
//
//        waitForStart();
//
//        ElapsedTime timer = new ElapsedTime();
//
//        while (opModeIsActive()) {
//            double dt = Math.max(timer.seconds(), 0.001);
//            timer.reset();
//
//            hwMap.pinpoint.update();
//            Pose2D pose = hwMap.pinpoint.getPosition();
//            double x = pose.getX(DistanceUnit.INCH);
//            double y = pose.getY(DistanceUnit.INCH);
//            double heading = pose.getHeading(AngleUnit.RADIANS);
//
//
//            // turret angle from the bore encoder
//            double turretAngle = encoderDirection * (hwMap.intakeMain2.getCurrentPosition() - encoderZero) / ticksPerDegree;
//
//            // if hive is 90 to the left on the field and the robot has turned 90 left, the turret target is 0
//            double angleToHive = Math.toDegrees(Math.atan2(hiveY - y, hiveX - x));
//            double target = angleToHive - Math.toDegrees(heading);
//
//            // wrap to -180 to 180, then keep it inside -90 to 90. so basically itll take short way around. idk if this works, this is lowk sketchy so remove if things go wrong
//            while (target > 180) target -= 360;
//            while (target < -180) target += 360;
//            target = Range.clip(target, minAngle, maxAngle);
//            double error = target - turretAngle;
//            double turretVelocity = (turretAngle - lastTurretAngle) / dt;
//            lastTurretAngle = turretAngle;
//
//            double power = 0;
//            if (Math.abs(error) > tolerance) {
//                power = kP * error - kD * turretVelocity + kS * Math.signum(error);
//            }
//
//            // limits
////            if (turretAngle >= maxAngle && power > 0) power = 0;
////            if (turretAngle <= minAngle && power < 0) power = 0;
//
//            double turretPower = Range.clip(power, -1, 1);
//
//            hwMap.turretservo1.setPower(servoDirection * turretPower);
//            hwMap.turretservo2.setPower(servoDirection * turretPower);
//
//            telemetry.addData("Pose", "%.1f, %.1f, %.1f", x, y, Math.toDegrees(heading));
//            telemetry.addData("Turret angle", "%.1f", turretAngle);
//            telemetry.addData("Turret target", "%.1f", target);
//            telemetry.addData("Error", "%.1f", error);
//            telemetry.addData("Power", "%.2f", power);
//            telemetry.update();
//
//            // drive
//            double max;
//
//            double axial   = -gamepad1.left_stick_y;
//            double lateral =  gamepad1.left_stick_x;
//            double yaw     =  gamepad1.right_stick_x;
//
//            double frontLeftPower  = axial + lateral + yaw;
//            double frontRightPower = axial - lateral - yaw;
//            double backLeftPower   = axial - lateral + yaw;
//            double backRightPower  = axial + lateral - yaw;
//
//            max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
//            max = Math.max(max, Math.abs(backLeftPower));
//            max = Math.max(max, Math.abs(backRightPower));
//
//            if (max > 1.0) {
//                frontLeftPower  /= max;
//                frontRightPower /= max;
//                backLeftPower   /= max;
//                backRightPower  /= max;
//            }
//
//            hwMap.DriveLeftFront.setPower(frontLeftPower);
//            hwMap.DriveRightFront.setPower(frontRightPower);
//            hwMap.DriveLeftBack.setPower(backLeftPower);
//            hwMap.DriveRightBack.setPower(backRightPower);
//
//        }
//
//        hwMap.turretservo1.setPower(0);
//
//    }
//
//
//}