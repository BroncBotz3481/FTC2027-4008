package org.firstinspires.ftc.teamcode.AllCode2027.TeleOp.LM2TeleOps;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.AllCode2027.TeleOp.RegressionTesting.InterpolatingDoubleTreeMap;
import org.firstinspires.ftc.teamcode.AllCode2027.TeleOp.HwMap;
import org.firstinspires.ftc.teamcode.AllCode2027.TuningStuff.Constants;

@TeleOp(name = "IDTM TeleOpLM2")
public class IDTM_Test extends OpMode {

    // =====================================================
    // ALLIANCE SELECTION
    // =====================================================

    // true = Red Alliance
    // false = Blue Alliance
    private boolean isRedAlliance = true;


    // =====================================================
    // SHOOTER CONSTANTS
    // =====================================================

    private double kS = 0.066;
    private double kV = 0.0001715;
    private double kP = 0.005;


    // =====================================================
    // TURRET CONSTANTS
    // =====================================================

    private double kPTurret = 0.000253;
    private double tolerance = 10;

    private int turretZeroOffset = 0;

    private double calculatedAngle = 0;
    private double turnAngle = 0;

    private double hiveX = 56.14;
    private double hiveY = 59.47;


    // =====================================================
    // PEDRO PATHING
    // =====================================================

    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();

    // Robot reset position (degrees)
    private final Pose resetPose = p.of(8, 133.5, 0);


    // =====================================================
    // HARDWARE AND SHOOTER MAP
    // =====================================================

    HwMap hwMap = new HwMap();

    private final InterpolatingDoubleTreeMap shooterMap =
            new InterpolatingDoubleTreeMap();


    // =====================================================
    // INITIALIZATION
    // =====================================================

    @Override
    public void init() {

        // Initialize PedroPathing and hardware
        follower = Constants.create(hardwareMap);
        hwMap.Map(hardwareMap);

        // Starting pose (degrees)
        follower.setPose(p.of(11.928, 121.277, 90));

        follower.update();

        // Configure intake motor
        hwMap.intakeMain2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        hwMap.intakeMain2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        // =================================================
        // SHOOTER DISTANCE MAP
        // =================================================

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
        shooterMap.put(70, 1225);
    }


    // =====================================================
    // MAIN TELEOP LOOP
    // =====================================================

    @Override
    public void loop() {

        follower.update();

        // Current robot position
        Pose robotPose = follower.pose();

        double currentX = robotPose.x();
        double currentY = robotPose.y();

        // Convert PedroPathing heading to degrees
        double headingDegrees = Math.toDegrees(robotPose.heading());


        // =================================================
        // ALLIANCE SELECTION
        // =================================================

        // Gamepad 1 X = Blue Alliance
        if (gamepad1.x) {
            isRedAlliance = false;
        }

        // Gamepad 1 B = Red Alliance
        if (gamepad1.b) {
            isRedAlliance = true;
        }


        // =================================================
        // HIVE SELECTION
        // =================================================

        if (isRedAlliance) {

            if (currentY < 72) {
                hiveX = 57.5;
                hiveY = 58;
            } else {
                hiveX = 57.5;
                hiveY = 86;
            }

        } else {

            if (currentY < 72) {
                hiveX = 84;
                hiveY = 58;
            } else {
                hiveX = 84;
                hiveY = 86;
            }
        }


        // =================================================
        // SHOOTER CONTROL
        // =================================================

        double distance = Math.hypot(
                hiveX - currentX,
                hiveY - currentY
        );

        double targetVelocity = shooterMap.get(distance);

        double currentVelocity = hwMap.PollenShooterRight.getVelocity();

        double error = targetVelocity - currentVelocity;

        double ff = (kV * targetVelocity) + kS;
        double fb = error * kP;

        double power = ff + fb;

        if (gamepad2.b) {
            hwMap.PollenShooterRight.setPower(power);
            hwMap.PollenShooterLeft.setPower(power);
        } else {
            hwMap.PollenShooterRight.setPower(0);
            hwMap.PollenShooterLeft.setPower(0);
        }


        // =================================================
        // INTAKE CONTROL
        // =================================================

        if (gamepad1.right_trigger > 0.2 ) {

            hwMap.intakeMain1.setPower(-0.8);
            hwMap.intakeMain2.setPower(-0.8);

        } else if (gamepad1.left_trigger > 0.2) {

            hwMap.intakeMain1.setPower(0.8);
            hwMap.intakeMain2.setPower(0.8);

        } else {

            hwMap.intakeMain1.setPower(0);
            hwMap.intakeMain2.setPower(0);
        }


        // =================================================
        // FLOWER INTAKE SERVO
        // =================================================

        if (gamepad1.left_bumper) {

            hwMap.flowerIntake.setPosition(
                    hwMap.flowerIntakeIntakingPos
            );

        } else if (gamepad1.right_bumper) {

            hwMap.flowerIntake.setPosition(
                    hwMap.flowerIntakeBasePos
            );

        } else if (gamepad1.dpad_up) {

            hwMap.flowerIntake.setPosition(
                    hwMap.flowerIntakeInspectionPos
            );
        }


        // =================================================
        // POLLEN GATE
        // =================================================

        if (gamepad2.right_bumper) {

            hwMap.gatePollen.setPosition(
                    hwMap.gatePollenOpenPos
            );

        } else if (gamepad2.left_bumper) {

            hwMap.gatePollen.setPosition(
                    hwMap.gatePollenClosePos
            );
        }


        // =================================================
        // ROBOT POSITION RESET
        // =================================================

        if (gamepad1.y) {
            follower.setPose(resetPose);
        }


        // =================================================
        // TURRET MANUAL STOP
        // =================================================

        if (gamepad1.dpad_down) {

            hwMap.turretservo1.setPower(0);
            hwMap.turretservo2.setPower(0);
        }


        // =================================================
        // TURRET AIMING
        // =================================================

        double dx = hiveX - currentX;
        double dy = hiveY - currentY;

        // Calculate absolute angle toward hive (degrees)
        calculatedAngle = Math.toDegrees(
                Math.atan2(dy, dx)
        );

        // Robot heading in degrees
        double turretStartingAngle = headingDegrees - 90;

        // Calculate required turret rotation
        turnAngle = normalizeDegrees(
                calculatedAngle - turretStartingAngle
        );


        // =================================================
        // TURRET MOTOR CONTROL
        // =================================================

        double ticksPerDegree = 16834 / 360.0;

        double curPos = hwMap.intakeMain2.getCurrentPosition();

        double targetTicks = ticksPerDegree * turnAngle;

        double errorTurret = targetTicks - curPos;

        double turretPower = errorTurret * kPTurret;

        turretPower = clip(turretPower, -1, 1);

        if (Math.abs(errorTurret) > tolerance) {

            hwMap.turretservo1.setPower(turretPower);
            hwMap.turretservo2.setPower(turretPower);

        } else {

            hwMap.turretservo1.setPower(0);
            hwMap.turretservo2.setPower(0);
        }


        // =================================================
        // POSE TELEMETRY
        // =================================================

        telemetry.addData("Robot X", currentX);
        telemetry.addData("Robot Y", currentY);
        telemetry.addData("Heading (Degrees)", headingDegrees);

        telemetry.addData(
                "Alliance",
                isRedAlliance ? "Red" : "Blue"
        );

        telemetry.addData("Calculated Hive Angle", calculatedAngle);
        telemetry.addData("Turret Turn Angle", turnAngle);
        telemetry.addData("targetV",targetVelocity);

        telemetry.addData("Actual_Velo",hwMap.PollenShooterRight.getVelocity());
        telemetry.update();



        // =================================================
// ROBOT-CENTRIC DRIVE CONTROL
// =================================================

        follower.manual(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );

        follower.update();
    }


    // =====================================================
    // HELPER METHODS
    // =====================================================

    // Normalize an angle to -180 to +180 degrees
    private double normalizeDegrees(double degrees) {

        return ((degrees + 270) % 360 + 360) % 360 - 180;
    }


    // Keep a value within a specified minimum and maximum
    private double clip(double value, double min, double max) {

        return Math.max(min, Math.min(max, value));
    }

}