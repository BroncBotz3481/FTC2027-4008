package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.TeleOp.RegressionTesting.InterpolatingDoubleTreeMap;
import org.firstinspires.ftc.teamcode.TuningStuff.Constants;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
@TeleOp(name = "IDTM TeleOpLM3TestingMethod1")
public class IDTM_TeleOpLM3Method1
        extends OpMode {

    // =====================================================
    // ALLIANCE SELECTION
    // =====================================================

    // true = Red Alliance
    // false = Blue Alliance

    private ElapsedTime timer = new ElapsedTime();
    double lastError = 0;


    private boolean isRedAlliance = true;


    // =====================================================
    // SHOOTER CONSTANTS
    // =====================================================

    private double kS = 0.15;
    private double kV = 0.000202;
    private double kP = 0.005;


    // =====================================================
    // TURRET CONSTANTS
    // =====================================================

    private double kPTurret = 0.000173;

    private double kDTurret = 0.000013;

    private double kSTurret = 0.053;

    private double tolerance = 10;

    private int turretZeroOffset = 0;

    private double calculatedAngle = 0;
    private double turnAngle = 0;

    private double hiveX = 57.5;
    private double hiveY = 58.5;


    // =====================================================
    // PEDRO PATHING
    // =====================================================

    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();

    // Robot reset position (degrees)
    private final Pose resetPoseLeft = p.of(8.5, 133, 0);

    private final Pose resetPoseRight = p.of(8.5, 8.5, 0);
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
        follower.setPose(p.of(58.5, 8.5, 270));

        follower.update();

        // Configure intake motor
        hwMap.intakeMain2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        hwMap.intakeMain2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        // =================================================
        // SHOOTER DISTANCE MAP
        // =================================================

        shooterMap.put(34, 1130);
        shooterMap.put(36, 1130);
        shooterMap.put(38, 1125);
        shooterMap.put(40, 1100);
        shooterMap.put(42, 1125);
        shooterMap.put(44, 1125);
        shooterMap.put(46.3, 1150);
        shooterMap.put(48, 1150);
        shooterMap.put(50, 1150);
        shooterMap.put(52, 1165);
        shooterMap.put(54, 1165);
        shooterMap.put(56, 1175);
        shooterMap.put(58, 1175);
        shooterMap.put(60, 1175);
        shooterMap.put(62, 1200);
        shooterMap.put(64, 1210);
        shooterMap.put(66, 1225);
        shooterMap.put(68, 1240);
        shooterMap.put(70, 1250);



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
//        if (gamepad1.x) {
//            isRedAlliance = false;
//        }
//
//        // Gamepad 1 B = Red Alliance
//        if (gamepad1.b) {
//            isRedAlliance = true;
//        }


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

// Motor connection diagnostics
        double leftCurrent = hwMap.PollenShooterLeft.getCurrent(CurrentUnit.AMPS);
        double rightCurrent = hwMap.PollenShooterRight.getCurrent(CurrentUnit.AMPS);

        boolean leftDisconnected = targetVelocity > 0 && leftCurrent < 0.1;
        boolean rightDisconnected = targetVelocity > 0 && rightCurrent < 0.1;
        // double currentVoltage = hwMap.VoltageSensor.getVoltage();

        // double CompensatedP  = power*(hwMap.NominalVoltage/currentVoltage);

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

        if (gamepad1.right_trigger > 0.2 || gamepad2.right_trigger >0.2 ) {

            hwMap.intakeMain1.setPower(-0.5);
            hwMap.intakeMain2.setPower(-0.5);

        } else if (gamepad1.left_trigger > 0.2 || gamepad2.left_trigger > 0.2) {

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

        if (gamepad1.x) {
            follower.setPose(resetPoseLeft);
        }
        if (gamepad1.b) {
            follower.setPose(resetPoseRight);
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


        double dt = timer.seconds();

        double derivative = 0;

        if (dt > 0.001) {
            derivative = (errorTurret - lastError) / dt;
        }

        double turretPower = (errorTurret * kPTurret)
                + (derivative * kDTurret) + (Math.signum(errorTurret) * kSTurret);

        lastError = errorTurret;
        timer.reset();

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
        telemetry.addData("actualVRight",hwMap.PollenShooterRight.getVelocity());
        telemetry.addData("actualVLeft(Tape)",hwMap.PollenShooterLeft.getVelocity());
        telemetry.addData("targetV",targetVelocity);
        telemetry.addData("Distance to hive", distance);

        telemetry.addData("Left Current (A)", leftCurrent);
        telemetry.addData("Right Current (A)", rightCurrent);

        telemetry.addData("Left Motor Status",
                leftDisconnected ? "CHECK CONNECTION" : "CONNECTED");

        telemetry.addData("Right Motor Status",
                rightDisconnected ? "CHECK CONNECTION" : "CONNECTED");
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