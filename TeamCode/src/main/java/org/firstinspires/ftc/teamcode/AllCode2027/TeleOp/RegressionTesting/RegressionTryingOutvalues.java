//
//package org.firstinspires.ftc.teamcode.AllCode2027.TeleOp.RegressionTesting;
//
//import com.pedropathing.api.PoseFactory;
//import com.pedropathing.drivetrain.DrivePowers;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.follower.ManualDrive;
//import com.pedropathing.math.Pose;
//
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.robotcore.util.ElapsedTime;
//
//import org.firstinspires.ftc.teamcode.AllCode2027.TuningStuff.Constants;
//import org.firstinspires.ftc.teamcode.AllCode2027.TeleOp.HwMap;
//@TeleOp(name = "Flywheel Regression Test", group = "Testing")
//public class RegressionTryingOutvalues extends OpMode {
//
//    HwMap hwMap = new HwMap();
//
//    private Follower follower;
//
//    private ElapsedTime runtime = new ElapsedTime();
//
//    private double kS = 0.066;
//    private double kV = 0.0001715;
//    private double kP = 0.005;
//
//    // Calibration data
//    private final double[] x1 = {
//            43, 45, 47, 49, 51, 53, 55,
//            57, 59, 61, 63, 65, 67
//    };
//
//    private final double[] z1 = {
//            1170, 1190, 1180, 1170, 1180,
//            1170, 1180, 1180, 1180, 1190,
//            1200, 1230, 1220
//    };
//
//    // Regression distance
//    private double testDistance = 55;
//
//    // Pedro positioning
//    private final PoseFactory p = PoseFactory.degrees();
//
//    private final Pose startPose = p.of(59, 8, 90);
//    private final Pose resetPose = p.of(132.5, 8.2, 180);
//
//    // Hood positions
//    private final double pollenHoodUp = 0.9;
//    private final double pollenHoodDown = 1.0;
//
//    // Regression function
//    public double getVelocity(double distance) {
//
//        if (distance <= x1[0]) {
//            return z1[0];
//        }
//
//        if (distance >= x1[x1.length - 1]) {
//            return z1[z1.length - 1];
//        }
//
//        for (int i = 0; i < x1.length - 1; i++) {
//
//            if (distance >= x1[i] &&
//                    distance <= x1[i + 1]) {
//
//                double slope =
//                        (z1[i + 1] - z1[i]) /
//                                (x1[i + 1] - x1[i]);
//
//                return z1[i] +
//                        slope * (distance - x1[i]);
//            }
//        }
//
//        return 0;
//    }
//
//    @Override
//    public void init() {
//
//        follower = Constants.create(hardwareMap);
//
//        hwMap.Map(hardwareMap);
//
//        // Initialize robot pose
//        follower.setPose(startPose);
//
//        telemetry.addLine("Flywheel Regression TeleOp Ready");
//        telemetry.update();
//    }
//
//    @Override
//    public void loop() {
//
//        // Update Pedro follower
//        follower.update();
//
//        Pose robotPose = follower.pose();
//
//        double x = robotPose.x();
//        double y = robotPose.y();
//
//        // =====================================
//        // GAMEPAD 1 - DRIVETRAIN
//        // =====================================
//
//        // =====================================
//        // MAIN INTAKE
//        // =====================================
//
//        if (gamepad1.right_trigger > 0.2) {
//
//            hwMap.intakeMain1.setPower(hwMap.intakePower);
//            hwMap.intakeMain2.setPower(hwMap.intakePower);
//
//        } else if (gamepad1.left_trigger > 0.2) {
//
//            hwMap.intakeMain1.setPower(hwMap.intakeSpitPower);
//            hwMap.intakeMain2.setPower(hwMap.intakeSpitPower);
//
//        } else {
//
//            hwMap.intakeMain1.setPower(0);
//            hwMap.intakeMain2.setPower(0);
//        }
//
//        // =====================================
//        // FLOWER INTAKE
//        // =====================================
//
//        if (gamepad1.left_bumper) {
//
//            hwMap.flowerIntake.setPosition(
//                    hwMap.flowerIntakeIntakingPos
//            );
//
//        } else if (gamepad1.right_bumper) {
//
//            hwMap.flowerIntake.setPosition(
//                    hwMap.flowerIntakeBasePos
//            );
//
//        } else if (gamepad1.dpad_up) {
//
//            hwMap.flowerIntake.setPosition(
//                    hwMap.flowerIntakeInspectionPos
//            );
//        }
//
//        // =====================================
//        // ROBOT POSE RESET
//        // =====================================
//
//        if (gamepad1.y) {
//            follower.setPose(resetPose);
//        }
//
//        // =====================================
//        // REGRESSION DISTANCE ADJUSTMENT
//        // =====================================
//
//        if (gamepad1.dpad_up) {
//            testDistance += 0.1;
//        }
//
//        if (gamepad1.dpad_down) {
//            testDistance -= 0.1;
//        }
//
//        // Keep distance within calibration range
//        testDistance = Math.max(43, Math.min(67, testDistance));
//
//        // =====================================
//        // GAMEPAD 2 - POLLEN CONTROLS
//        // =====================================
//
//        // Pollen gate
//        if (gamepad2.right_bumper) {
//
//            hwMap.gatePollen.setPosition(
//                    hwMap.gatePollenOpenPos
//            );
//
//        } else if (gamepad2.left_bumper) {
//
//            hwMap.gatePollen.setPosition(
//                    hwMap.gatePollenClosePos
//            );
//        }
//
//        // Pollen hood
//        if (gamepad2.dpad_up) {
//
//            hwMap.HoodPollen.setPosition(
//                    pollenHoodUp
//            );
//
//        } else if (gamepad2.dpad_down) {
//
//            hwMap.HoodPollen.setPosition(
//                    pollenHoodDown
//            );
//        }
//
//        // =====================================
//        // FLYWHEEL REGRESSION
//        // =====================================
//
//        double targetVelocity = getVelocity(testDistance);
//
//        double currentVelocity =
//                hwMap.PollenShooterRight.getVelocity();
//
//        double error = targetVelocity - currentVelocity;
//
//        double ff = (kV * targetVelocity) + kS;
//
//        double fb = error * kP;
//
//        double power = ff + fb;
//
//        // Shooter activation
//        if (gamepad2.b) {
//
//            hwMap.PollenShooterLeft.setPower(power);
//            hwMap.PollenShooterRight.setPower(power);
//
//        } else {
//
//            hwMap.PollenShooterLeft.setPower(0);
//            hwMap.PollenShooterRight.setPower(0);
//        }
//
//        // =====================================
//        // PEDRO FIELD-CENTRIC DRIVING
//        // =====================================
//
//        DrivePowers powers = ManualDrive.fieldCentric(
//                gamepad1.left_stick_y,
//                gamepad1.left_stick_x,
//                -gamepad1.right_stick_x,
//                follower.pose().heading()
//        );
//
//        follower.manual(powers);
//        follower.update();
//
//        // =====================================
//        // TELEMETRY
//        // =====================================
//
//        telemetry.addLine("=== ROBOT TELEOP ===");
//
//        telemetry.addData("Robot X", "%.2f", x);
//        telemetry.addData("Robot Y", "%.2f", y);
//
//        telemetry.addLine("---------------------------");
//
//        telemetry.addLine("=== FLYWHEEL REGRESSION ===");
//
//        telemetry.addData(
//                "Test Distance",
//                "%.2f",
//                testDistance
//        );
//
//        telemetry.addData(
//                "Target Velocity",
//                "%.2f",
//                targetVelocity
//        );
//
//        telemetry.addData(
//                "Current Velocity",
//                "%.2f",
//                currentVelocity
//        );
//
//        telemetry.addData(
//                "Velocity Error",
//                "%.2f",
//                error
//        );
//
//        telemetry.addData(
//                "Shooter Power",
//                "%.3f",
//                power
//        );
//
//        telemetry.addLine("---------------------------");
//
//        telemetry.addLine("=== CALIBRATION DATA ===");
//
//        for (int i = 0; i < x1.length; i++) {
//
//            telemetry.addData(
//                    "Point " + (i + 1),
//                    "%.0f -> %.0f",
//                    x1[i],
//                    z1[i]
//            );
//        }
//
//        telemetry.update();
//    }
//}
