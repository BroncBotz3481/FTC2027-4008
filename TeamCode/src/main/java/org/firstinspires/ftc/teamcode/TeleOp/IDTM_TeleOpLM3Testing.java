package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.TeleOp.RegressionTesting.InterpolatingDoubleTreeMap;
import org.firstinspires.ftc.teamcode.TuningStuff.Constants;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@TeleOp(name = "IDTM TeleOpLM3Testing")
public class IDTM_TeleOpLM3Testing extends OpMode {

    private ElapsedTime timer = new ElapsedTime();
    double lastError = 0;

    private boolean isRedAlliance = true;

    private double kS = 0.15;
    private double kV = 0.000202;
    private double kP = 0.005;

    private double kPTurret = 0.000173;
    private double kDTurret = 0.000013;
    private double kSTurret = 0.053;

    private double tolerance = 10;

    // Raw encoder reading that counts as turret zero
    private int turretZeroOffset = 0;

    // true = auto-aim paused, driver controls the turret
    private boolean turretManualMode = false;
    private boolean lastDpadDown = false;

    // Manual turret speed (tune this)
    private double turretJogPower = 0.2;

    private double calculatedAngle = 0;
    private double turnAngle = 0;

    private double hiveX = 57.5;
    private double hiveY = 58.5;

    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();

    private final Pose resetPoseLeft = p.of(8.5, 133, 0);
    private final Pose resetPoseRight = p.of(8.5, 8.5, 0);

    HwMap hwMap = new HwMap();

    private final InterpolatingDoubleTreeMap shooterMap =
            new InterpolatingDoubleTreeMap();

    @Override
    public void init() {

        follower = Constants.create(hardwareMap);
        hwMap.Map(hardwareMap);

        follower.setPose(p.of(58.5, 8.5, 180));
        follower.update();

        // This port also reads the turret encoder, so this reset
        // makes the turret's current position zero
        hwMap.intakeMain2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        hwMap.intakeMain2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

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

    @Override
    public void loop() {

        follower.update();

        Pose robotPose = follower.pose();

        double currentX = robotPose.x();
        double currentY = robotPose.y();

        double headingDegrees = Math.toDegrees(robotPose.heading());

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

        double leftCurrent = hwMap.PollenShooterLeft.getCurrent(CurrentUnit.AMPS);
        double rightCurrent = hwMap.PollenShooterRight.getCurrent(CurrentUnit.AMPS);

        boolean leftDisconnected = targetVelocity > 0 && leftCurrent < 0.1;
        boolean rightDisconnected = targetVelocity > 0 && rightCurrent < 0.1;

        if (gamepad2.b) {
            hwMap.PollenShooterRight.setPower(power);
            hwMap.PollenShooterLeft.setPower(power);
        } else {
            hwMap.PollenShooterRight.setPower(0);
            hwMap.PollenShooterLeft.setPower(0);
        }

        if (gamepad1.right_trigger > 0.2 || gamepad2.right_trigger > 0.2) {

            hwMap.intakeMain1.setPower(-0.8);
            hwMap.intakeMain2.setPower(-0.8);

        } else if (gamepad1.left_trigger > 0.2 || gamepad2.left_trigger > 0.2) {

            hwMap.intakeMain1.setPower(0.8);
            hwMap.intakeMain2.setPower(0.8);

        } else {

            hwMap.intakeMain1.setPower(0);
            hwMap.intakeMain2.setPower(0);
        }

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

        if (gamepad2.right_bumper) {

            hwMap.gatePollen.setPosition(
                    hwMap.gatePollenOpenPos
            );

        } else if (gamepad2.left_bumper) {

            hwMap.gatePollen.setPosition(
                    hwMap.gatePollenClosePos
            );
        }

        if (gamepad1.x) {
            follower.setPose(resetPoseLeft);
        }

        if (gamepad1.b) {
            follower.setPose(resetPoseRight);
        }

        // =================================================
        // TURRET AIMING
        // =================================================

        double dx = hiveX - currentX;
        double dy = hiveY - currentY;

        calculatedAngle = Math.toDegrees(
                Math.atan2(dy, dx)
        );

        double turretStartingAngle = headingDegrees - 90;

        turnAngle = normalizeDegrees(
                calculatedAngle - turretStartingAngle
        );

        // =================================================
        // TURRET MANUAL CONTROL AND RE-ZERO
        // =================================================

        double ticksPerDegree = 16834 / 360.0;

        int rawTurretPos = hwMap.intakeMain2.getCurrentPosition();

        boolean justZeroed = false;

        // D-pad left/right pauses auto-aim
        if (gamepad1.dpad_left || gamepad1.dpad_right) {
            turretManualMode = true;
        }

        // D-pad down = this is the new zero (only works while paused)
        if (gamepad1.dpad_down && !lastDpadDown && turretManualMode) {
            turretZeroOffset = rawTurretPos;
            turretManualMode = false;
            justZeroed = true;
        }
        lastDpadDown = gamepad1.dpad_down;

        // Y = go back to auto-aim and keep the old zero
        if (gamepad1.y) {
            turretManualMode = false;
        }

        // =================================================
        // TURRET MOTOR CONTROL
        // =================================================

        double curPos = rawTurretPos - turretZeroOffset;

        double targetTicks = ticksPerDegree * turnAngle;

        double errorTurret = targetTicks - curPos;

        // Moving the zero makes the error jump, so skip that jump
        // to keep the derivative from spiking
        if (justZeroed) {
            lastError = errorTurret;
        }

        double dt = timer.seconds();

        double derivative = 0;

        if (dt > 0.001) {
            derivative = (errorTurret - lastError) / dt;
        }

        // Updated in manual mode too, so resuming auto-aim is smooth
        lastError = errorTurret;
        timer.reset();

        double turretPower = 0;

        if (turretManualMode) {

            // Turret stops when neither button is held
            if (gamepad1.dpad_left) {
                turretPower = turretJogPower;
            } else if (gamepad1.dpad_right) {
                turretPower = -turretJogPower;
            }

        } else if (Math.abs(errorTurret) > tolerance) {

            turretPower = (errorTurret * kPTurret)
                    + (derivative * kDTurret)
                    + (Math.signum(errorTurret) * kSTurret);

            turretPower = clip(turretPower, -1, 1);
        }

        hwMap.turretservo1.setPower(turretPower);
        hwMap.turretservo2.setPower(turretPower);

        // =================================================
        // TELEMETRY
        // =================================================

        telemetry.addData("Robot X", currentX);
        telemetry.addData("Robot Y", currentY);
        telemetry.addData("Heading (Degrees)", headingDegrees);

        telemetry.addData(
                "Alliance",
                isRedAlliance ? "Red" : "Blue"
        );

        telemetry.addData("Turret Mode", turretManualMode ? "MANUAL" : "AUTO");
        telemetry.addData("Turret Pos (deg)", curPos / ticksPerDegree);
        telemetry.addData("Turret Zero Offset", turretZeroOffset);

        telemetry.addData("Calculated Hive Angle", calculatedAngle);
        telemetry.addData("Turret Turn Angle", turnAngle);
        telemetry.addData("actualVRight", hwMap.PollenShooterRight.getVelocity());
        telemetry.addData("actualVLeft(Tape)", hwMap.PollenShooterLeft.getVelocity());
        telemetry.addData("targetV", targetVelocity);
        telemetry.addData("Distance to hive", distance);

        telemetry.addData("Left Current (A)", leftCurrent);
        telemetry.addData("Right Current (A)", rightCurrent);

        telemetry.addData(
                "Left Motor Status",
                leftDisconnected ? "CHECK CONNECTION" : "CONNECTED"
        );

        telemetry.addData(
                "Right Motor Status",
                rightDisconnected ? "CHECK CONNECTION" : "CONNECTED"
        );

        telemetry.update();

        // =================================================
        // FIELD-CENTRIC DRIVE CONTROL
        // =================================================

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x,
                follower.pose().heading()
        );

        follower.manual(powers);
        follower.update();
    }

    // Wraps to the -180 to +180 range AND adds 90 degrees.
    // The turret aiming relies on that 90, so don't remove it.
    private double normalizeDegrees(double degrees) {
        return ((degrees + 270) % 360 + 360) % 360 - 180;
    }

    private double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}