package org.firstinspires.ftc.teamcode.AllCode2027.TeleOp.LM2TeleOps;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.AllCode2027.TeleOp.OpModeStorage;
import org.firstinspires.ftc.teamcode.AllCode2027.TeleOp.RegressionTesting.InterpolatingDoubleTreeMap;
import org.firstinspires.ftc.teamcode.AllCode2027.TeleOp.HwMap;
import org.firstinspires.ftc.teamcode.AllCode2027.TuningStuff.Constants;


@TeleOp
public class IDTM_TeleOp extends OpMode {

    private boolean isRedAlliance = true;


    private double kS = 0.066, kV = 0.0001715, kP = 0.005;

    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();


  //  private final Pose startPose = p.of(59, 8, 270);
    private final Pose resetPose = p.of(9, 8, 90);

    private int turretZeroOffset = 0;


    double hiveX = 56.14;
    double hiveY = 59.47;
    private double kPTurret = 0.000253;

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
    public void start() {
        if (OpModeStorage.autonomousEndPose != null) {
            follower.setPose(OpModeStorage.autonomousEndPose);
        }
        follower.update();
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        hwMap.Map(hardwareMap);
      //  follower.setPose(auto);
        hwMap.intakeMain2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
       // hwMap.intakeMain2.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
      //  follower.setPose(startPose);

        hwMap.Map(hardwareMap);

        if (OpModeStorage.turretZeroedInAuto) {
            // Keep the exact zero reference from before Auto started
            turretZeroOffset = OpModeStorage.turretZeroTicks;
        } else {
            // Standalone TeleOp practice run (no Auto ran first): zero at current spot
            turretZeroOffset = hwMap.intakeMain2.getCurrentPosition();
        }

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

        if (gamepad2.dpad_down) {
            turretZeroOffset = hwMap.intakeMain2.getCurrentPosition();
            OpModeStorage.turretZeroTicks = turretZeroOffset;
        }

        if (gamepad2.b) {
            hwMap.PollenShooterRight.setPower(power);
            hwMap.PollenShooterLeft.setPower(power);
        } else if(gamepad2.y) {
            hwMap.PollenShooterRight.setPower(0);
            hwMap.PollenShooterLeft.setPower(0);
        }

        if (gamepad1.right_trigger > 0.2) {
            hwMap.intakeMain1.setPower(hwMap.intakePower);
            hwMap.intakeMain2.setPower(hwMap.intakePower);
        } else if (gamepad1.left_trigger > 0.2) {
            hwMap.intakeMain1.setPower(hwMap.intakeSpitPower);
            hwMap.intakeMain2.setPower(hwMap.intakeSpitPower);
        } else if(gamepad2.right_trigger > 0.2) {
            hwMap.intakeMain1.setPower(hwMap.intakePower);
            hwMap.intakeMain2.setPower(hwMap.intakePower);
        }
        else if(gamepad2.left_trigger > 0.2) {
            hwMap.intakeMain1.setPower(hwMap.intakeSpitPower);
            hwMap.intakeMain2.setPower(hwMap.intakeSpitPower);
        }




        if (gamepad1.left_bumper) {
            hwMap.flowerIntake.setPosition(hwMap.flowerIntakeIntakingPos);
        } else if (gamepad1.right_bumper) {
            hwMap.flowerIntake.setPosition(hwMap.flowerIntakeBasePos);
        } else if (gamepad1.dpad_up) {
            hwMap.flowerIntake.setPosition(hwMap.flowerIntakeInspectionPos);
        }

        if (gamepad2.right_bumper) {
            hwMap.gatePollen.setPosition(hwMap.gatePollenOpenPos);
        }

        if (gamepad2.left_bumper) {
            hwMap.gatePollen.setPosition(hwMap.gatePollenClosePos);
        }

        if(gamepad1.y){
            follower.setPose(resetPose);
        }

        if(gamepad1.dpad_down){
            hwMap.turretservo1.setPower(0);
            hwMap.turretservo2.setPower(0);
        }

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

        double heading = Math.toDegrees(robotPose.heading());

        // Your original turret starting-angle calculation.
        double turretStartingAngle = heading - 90;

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

            DrivePowers powers = ManualDrive.fieldCentric(
                    -gamepad1.left_stick_y,
                    gamepad1.left_stick_x,
                    gamepad1.right_stick_x,
                    follower.pose().heading()
            );
            follower.manual(powers);
            follower.update();

    }

    private double normalizeDegrees ( double degrees){
        return ((degrees + 180) % 360 + 360) % 360 - 180;
    }
    // Keeps a value within a specified minimum and maximum.
    private double clip ( double value, double min, double max){
        return Math.max(min, Math.min(max, value));
    }
}
