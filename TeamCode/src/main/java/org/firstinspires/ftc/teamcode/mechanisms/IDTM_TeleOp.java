package org.firstinspires.ftc.teamcode.mechanisms;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.mechanisms.InterpolatingDoubleTreeMap;
import org.firstinspires.ftc.teamcode.pedro.TeleOp.HwMap;
import org.firstinspires.ftc.teamcode.pedro.TuningStuff.Constants;


@TeleOp
public class IDTM_TeleOp extends OpMode {

    private boolean isRedAlliance = true;


    private double kS = 0.066, kV = 0.0001715, kP = 0.005;

    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();

    private final Pose startPose = p.of(59, 8, 270);
  //  private final Pose resetPose = p.of(9, 8, 90);


    double hiveX = 56.14;
    double hiveY = 59.47;
    private double kPTurret = 0.000253;

    // How close the turret must be to its target before stopping
    private double tolerance = 10;

    // Current turret encoder position
    private double curPositionTurret = 0;

    // Calculated angle to the hive
    private double calculatedAngle = 0;

    // Target angle relative to the robot
    private double turnAngle = 0;


    private final InterpolatingDoubleTreeMap shooterMap = new InterpolatingDoubleTreeMap();
    HwMap hwMap = new HwMap();

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        hwMap.Map(hardwareMap);
        follower.setPose(startPose);
        hwMap.intakeMain2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        hwMap.intakeMain2.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        follower.setPose(startPose);

        hwMap.Map(hardwareMap);
        //Distance in one column and speed in the other
//        shooterMap.put(47, 1180);
//        shooterMap.put(49, 1170);
//        shooterMap.put(51, 1180);
//        shooterMap.put(53, 1170);
//        shooterMap.put(55, 1180);
//        shooterMap.put(57, 1180);
//        shooterMap.put(59, 1180);
//        shooterMap.put(61, 1190);
//        shooterMap.put(63, 1200);
//        shooterMap.put(65, 1230);
//        shooterMap.put(67, 1220);

        shooterMap.put(40, 1100);
        shooterMap.put(44, 1100);
        shooterMap.put(47, 1125);
        shooterMap.put(50, 1150);
        shooterMap.put(53, 1150);
        shooterMap.put(55, 1150);
        shooterMap.put(57, 1150);
        shooterMap.put(60, 1175);
        shooterMap.put(62, 1175);
        shooterMap.put(65.5, 1200);
        shooterMap.put(68.1, 1225);
        shooterMap.put(70,  1225);

    }

    @Override
    public void loop() {
        follower.update();
        Pose robotPose = follower.pose();

        double x = robotPose.x();
        double y = robotPose.y();


        double distance = Math.hypot(hiveX - x, hiveY - y);

        //   double currentDistance = distance; // Replace with AprilTag / Limelight / distance sensor
        double targetVelocity = shooterMap.get(distance);

        double currentVelocity = hwMap.PollenShooterRight.getVelocity();
        double error = targetVelocity - currentVelocity;
        double ff = (kV * targetVelocity) + kS;
        double fb = error * kP;
        double power = ff + fb;

        if (gamepad1.b) {
            hwMap.PollenShooterRight.setPower(power);
            hwMap.PollenShooterLeft.setPower(power);
        } else {
            hwMap.PollenShooterRight.setPower(0);
            hwMap.PollenShooterLeft.setPower(0);
        }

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
        if (gamepad1.right_bumper) {
            hwMap.gatePollen.setPosition(hwMap.gatePollenOpenPos);
        }

        if (gamepad1.left_bumper) {
            hwMap.gatePollen.setPosition(hwMap.gatePollenClosePos);
        }



        // Update PedroPathing
        follower.update();

        // Get the robot's current pose
        double currentX = robotPose.x();
        double currentY = robotPose.y();


        // -----------------------------------------------------
        // ALLIANCE AND HIVE SELECTION
        // -----------------------------------------------------

        // First, determine which side of the field the robot is on.
        // Then select the correct hive based on the alliance.

        if (isRedAlliance) {

            // RED ALLIANCE

            if (currentY < 72) {

                // Robot is below the centerline
                hiveX = 57.5;
                hiveY = 58;

            } else {

                // Robot is above or on the centerline
                hiveX = 57.5;
                hiveY = 86;
            }

        } else {

            // BLUE ALLIANCE

            if (currentY < 72) {

                // Robot is below the centerline
                hiveX = 84;
                hiveY = 58;

            } else {

                // Robot is above or on the centerline
                hiveX = 84;
                hiveY = 86;
            }
        }

        double dx = hiveX - currentX;
        double dy = hiveY - currentY;

        // Calculate the absolute angle from the robot to the hive.

            calculatedAngle = Math.toDegrees(Math.atan2(dy, dx));





        // Get the robot's current heading in degrees.
        double heading = Math.toDegrees(robotPose.heading());

        // Your original turret starting-angle calculation.
        double turretStartingAngle = heading + 180;

        // Calculate the angle the turret needs to turn.
        // Normalize it so the result stays between -180 and +180.
        turnAngle = normalizeDegrees(calculatedAngle - turretStartingAngle);


        double ticksPerDegree = 16834 / 360.0;

        // Read the current turret encoder position.
        double curPos = hwMap.intakeMain2.getCurrentPosition();

        // Convert the desired turret angle into encoder ticks.
        double targetTicks = ticksPerDegree * turnAngle;

        // Calculate the difference between the target and current position.
        double errorTurret = targetTicks - curPos;

        // Proportional feedback.
        double turretPower = errorTurret * kPTurret;

        // Limit motor power to prevent commands outside [-1, 1].
        turretPower = clip(turretPower, -1, 1);

        // Move the turret until it reaches the target.
        if (Math.abs(errorTurret) > tolerance) {

            hwMap.turretservo1.setPower(turretPower);
            hwMap.turretservo2.setPower(turretPower);

        } else {

            // Stop the turret once it is within tolerance.
            hwMap.turretservo1.setPower(0);
            hwMap.turretservo2.setPower(0);
        }








        double max;
        double axial = -gamepad1.left_stick_y;
        double lateral = gamepad1.left_stick_x;
        double yaw = gamepad1.right_stick_x;

        double frontLeftPower = axial + lateral + yaw;
        double frontRightPower = axial - lateral - yaw;
        double backLeftPower = axial - lateral + yaw;
        double backRightPower = axial + lateral - yaw;

        // Normalize the values so no wheel power exceeds 100%
        // This ensures that the robot maintains the desired motion.
        max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
        max = Math.max(max, Math.abs(backLeftPower));
        max = Math.max(max, Math.abs(backRightPower));

        if (max > 1.0) {
            frontLeftPower /= max;
            frontRightPower /= max;
            backLeftPower /= max;
            backRightPower /= max;
        }

        hwMap.DriveLeftFront.setPower(frontLeftPower);
        hwMap.DriveRightFront.setPower(frontRightPower);
        hwMap.DriveLeftBack.setPower(backLeftPower);
        hwMap.DriveRightBack.setPower(backRightPower);

        telemetry.addData("X", x);
        telemetry.addData("Y", y);
        telemetry.addData("Left Velocity", hwMap.PollenShooterLeft.getVelocity());
        telemetry.addData("Right Velocity", hwMap.PollenShooterRight.getVelocity());
        telemetry.addData("Distance", distance);
        telemetry.addData("Target", targetVelocity);

        telemetry.update();
        telemetry.update();

    }
    private double normalizeDegrees ( double degrees){
        return ((degrees + 180) % 360 + 360) % 360 - 180;
    }
    // Keeps a value within a specified minimum and maximum.
    private double clip ( double value, double min, double max){
        return Math.max(min, Math.min(max, value));
    }



}
