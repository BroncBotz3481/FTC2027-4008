package org.firstinspires.ftc.teamcode.AllCode2027.TeleOp.RegressionTesting;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.AllCode2027.TuningStuff.Constants;
import org.firstinspires.ftc.teamcode.AllCode2027.TeleOp.HwMap;

@TeleOp(name = "RegressionTestingFlywheelVelocity")
public class Regression extends LinearOpMode {
//this ones on the drivetstation

    HwMap hwMap = new HwMap();
    Follower follower;

    // Hive position in Pedro coordinates (inches), center of the field
    // TODO: measure the exact spot
    double hiveX = 57.5;
    double hiveY = 58.5;

    // Start pose in Pedro coordinates (heading in radians)
    double startX = 58.5;
    double startY = 8.5;
    double startHeading = Math.toRadians(270);

    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(58.5, 8.5, 180);


    private double kS = 0.15;
    private double kV = 0.000202;
    private double kP = 0.005;

    double[] stepSizes = {10, 25, 50, 100};
    int stepIndex = 2;
    double targetVelocity = 0;
    boolean lastUp, lastDown, lastA;

    @Override
    public void runOpMode() {

        hwMap.Map(hardwareMap);

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        waitForStart();

        while (opModeIsActive()) {
            follower.update();
            Pose robotPose = follower.pose();
            double x = robotPose.x();
            double y = robotPose.y();

//            if (gamepad1.b){
//                hwMap.HoodPollen.setPosition(0.69);
//            }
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

            if (gamepad1.right_bumper) hwMap.gatePollen.setPosition(hwMap.gatePollenOpenPos);
            if (gamepad1.left_bumper) hwMap.gatePollen.setPosition(hwMap.gatePollenClosePos);

            double distance = Math.hypot(hiveX - x, hiveY - y);




            if (gamepad1.dpad_up && !lastUp) targetVelocity += stepSizes[stepIndex];
            if (gamepad1.dpad_down && !lastDown) targetVelocity -= stepSizes[stepIndex];
            if (gamepad1.a && !lastA) stepIndex = (stepIndex + 1) % stepSizes.length;
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastA = gamepad1.a;

            if (targetVelocity < 0) targetVelocity = 0;

            // shooter (same math as the teleop)
            if (targetVelocity > 0) {
                double shooterError = targetVelocity - hwMap.PollenShooterRight.getVelocity();

                double feedforward = (kV * targetVelocity )+ kS;

                double feedback = shooterError * kP;
                double shooterPower = (feedback+feedforward);

                hwMap.PollenShooterRight.setPower(shooterPower);
                hwMap.PollenShooterLeft.setPower(shooterPower);
            } else {
                hwMap.PollenShooterRight.setPower(0);
                hwMap.PollenShooterLeft.setPower(0);
            }

            double max;

            // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
            double axial   = -gamepad1.left_stick_y;  // Note: pushing stick forward gives negative value
            double lateral =  gamepad1.left_stick_x;
            double yaw     =  gamepad1.right_stick_x;

            // Combine the joystick requests for each axis-motion to determine each wheel's power.
            // Set up a variable for each drive wheel to save the power level for telemetry.
            double frontLeftPower  = axial + lateral + yaw;
            double frontRightPower = axial - lateral - yaw;
            double backLeftPower   = axial - lateral + yaw;
            double backRightPower  = axial + lateral - yaw;

            // Normalize the values so no wheel power exceeds 100%
            // This ensures that the robot maintains the desired motion.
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



            telemetry.addData("Robot X", x);
            telemetry.addData("Robot Y", y);
            telemetry.addData("Robot Heading (deg)", Math.toDegrees(robotPose.heading()));
            telemetry.addData("Distance to hive", distance);
            telemetry.addData("Target velocity", targetVelocity);
            telemetry.addData("Left velocity", hwMap.PollenShooterLeft.getVelocity());
            telemetry.addData("Right velocity", hwMap.PollenShooterRight.getVelocity());
            telemetry.addData("Step size", stepSizes[stepIndex]);
            telemetry.update();
        }
        hwMap.PollenShooterRight.setPower(0);
        hwMap.PollenShooterLeft.setPower(0);
    }
}