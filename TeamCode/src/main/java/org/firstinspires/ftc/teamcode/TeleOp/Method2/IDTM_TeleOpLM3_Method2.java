package org.firstinspires.ftc.teamcode.TeleOp.Method2;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.TeleOp.HwMap;
import org.firstinspires.ftc.teamcode.TeleOp.RegressionTesting.InterpolatingDoubleTreeMap;
import org.firstinspires.ftc.teamcode.TuningStuff.Constants;

@TeleOp(name = "IDTM TeleOpLM3 Method1")
public class IDTM_TeleOpLM3_Method2
        extends OpMode {

    // =====================================================
    // ALLIANCE SELECTION
    // =====================================================

    // true = Red Alliance
    // false = Blue Alliance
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

    // Gains are in TurretController. Gearing, limits and trims are in TurretConfig.
    private final TurretController turret = new TurretController();
    private long lastLoopNanos = System.nanoTime();

    // Reading motor current is slow, so it is only refreshed 4 times per second
    private double leftCurrent = 0;
    private double rightCurrent = 0;
    private long lastCurrentNanos = 0;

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
    // SHOOT ON THE MOVE
    // =====================================================

    // false = aim straight at the hive, as if the robot were standing still
    private boolean shootOnTheMove = true;

    // Distance (in) -> seconds from the ball leaving the shooter to reaching the hive
    private final InterpolatingDoubleTreeMap shotTimeMap =
            new InterpolatingDoubleTreeMap();

    // The lead fades in between these robot speeds (in/s), so sensor noise at rest does nothing
    private static final double LEAD_START_SPEED = 1;
    private static final double LEAD_FULL_SPEED = 4;
    private static final double LEAD_ACCEL_FILTER_SEC = 0.05;

    private double lastShotVx = 0, lastShotVy = 0;
    private double shotAx = 0, shotAy = 0;
    private long lastLeadNanos = 0;


    // =====================================================
    // INITIALIZATION
    // =====================================================

    @Override
    public void init() {

        // Initialize PedroPathing and hardware
        follower = Constants.create(hardwareMap);
        hwMap.Map(hardwareMap);
        TurretConfig.configureServos(hwMap.turretservo1, hwMap.turretservo2);

        // Starting pose (degrees)
        follower.setPose(p.of(11.928, 121.277, 90));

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

        // TODO: ESTIMATES. Replace with times measured from slow-motion video.
        shotTimeMap.put(34, 0.40);
        shotTimeMap.put(50, 0.50);
        shotTimeMap.put(70, 0.62);

        // Read all encoders of a hub at once. loop() clears the cache every time.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }


    // =====================================================
    // MAIN TELEOP LOOP
    // =====================================================

    @Override
    public void loop() {

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.clearBulkCache();
        }

        // =================================================
        // ROBOT-CENTRIC DRIVE CONTROL
        // =================================================

        follower.manual(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );

        // Only once per loop: every update reads the odometry again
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

        // The ball keeps the robot's speed while it flies, so aim at a point that is shifted
        // backwards by (robot speed x flight time). Standing still, this is just the hive.
        Velocity robotVelocity = follower.velocity();

        double speed = Math.hypot(robotVelocity.vx, robotVelocity.vy);
        double lead = !shootOnTheMove ? 0 : Math.max(0, Math.min(1,
                (speed - LEAD_START_SPEED) / (LEAD_FULL_SPEED - LEAD_START_SPEED)));
        double shotVx = robotVelocity.vx * lead;
        double shotVy = robotVelocity.vy * lead;

        double aimX = hiveX;
        double aimY = hiveY;
        double shotTime = 0;

        // Flight time depends on the distance to the shifted point, so repeat until it settles
        for (int i = 0; i < 5; i++) {
            shotTime = shotTimeMap.get(Math.hypot(aimX - currentX, aimY - currentY));
            aimX = hiveX - shotVx * shotTime;
            aimY = hiveY - shotVy * shotTime;
        }

        // The aim point itself moves while the robot speeds up or slows down
        long leadNanos = System.nanoTime();
        double leadDt = (leadNanos - lastLeadNanos) / 1e9;
        if (lastLeadNanos == 0 || leadDt > 0.15) {
            shotAx = 0;
            shotAy = 0;
        } else if (leadDt > 0) {
            double blend = leadDt / (LEAD_ACCEL_FILTER_SEC + leadDt);
            shotAx += blend * ((shotVx - lastShotVx) / leadDt - shotAx);
            shotAy += blend * ((shotVy - lastShotVy) / leadDt - shotAy);
        }
        lastLeadNanos = leadNanos;
        lastShotVx = shotVx;
        lastShotVy = shotVy;

        double distance = Math.hypot(
                aimX - currentX,
                aimY - currentY
        );

        double targetVelocity = shooterMap.get(distance);

        double currentVelocity = hwMap.PollenShooterRight.getVelocity();

        double error = targetVelocity - currentVelocity;

        double ff = (kV * targetVelocity) + kS;
        double fb = error * kP;

        double power = ff + fb;

        if (System.nanoTime() - lastCurrentNanos > 250_000_000L) {
            leftCurrent = hwMap.PollenShooterLeft.getCurrent(CurrentUnit.AMPS);
            rightCurrent = hwMap.PollenShooterRight.getCurrent(CurrentUnit.AMPS);
            lastCurrentNanos = System.nanoTime();
        }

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
        // TURRET AIMING
        // =================================================

        double dx = aimX - currentX;
        double dy = aimY - currentY;

        // Calculate absolute angle toward the aim point (degrees)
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

        // How fast turnAngle is changing because the robot is driving and turning
        double turnRate = TurretController.turnRateDegPerSec(
                dx, dy,
                robotVelocity.vx + shotAx * shotTime,
                robotVelocity.vy + shotAy * shotTime,
                robotVelocity.omega
        );

        double turretPower = 0;

        // Hold gamepad 1 D-pad down to stop the turret
        if (gamepad1.dpad_down) {
            turret.reset();
        } else {
            turretPower = turret.update(
                    turnAngle, turnRate, hwMap.intakeMain2.getCurrentPosition()
            );
        }

        TurretConfig.setServos(
                hwMap.turretservo1, hwMap.turretservo2, turretPower, turretPower
        );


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
        telemetry.addData("Turret Error (deg)", "%.2f", turret.getErrorDeg());
        telemetry.addData("Turret Status", gamepad1.dpad_down ? "STOPPED"
                : !turret.isReachable() ? "END OF TRAVEL"
                : turret.atTarget() ? "ON TARGET" : "AIMING");
        long loopNanos = System.nanoTime();
        telemetry.addData("Loop Time (ms)", "%.0f", (loopNanos - lastLoopNanos) / 1e6);
        lastLoopNanos = loopNanos;
        telemetry.addData("actualVRight",hwMap.PollenShooterRight.getVelocity());
        telemetry.addData("actualVLeft(Tape)",hwMap.PollenShooterLeft.getVelocity());
        telemetry.addData("targetV",targetVelocity);
        telemetry.addData("Aim distance", distance);
        telemetry.addData("Shot lead (in)", "%.1f", Math.hypot(aimX - hiveX, aimY - hiveY));
        telemetry.addData("Left Current (A)", leftCurrent);
        telemetry.addData("Right Current (A)", rightCurrent);

        telemetry.addData("Left Motor Status",
                leftDisconnected ? "CHECK CONNECTION" : "CONNECTED");

        telemetry.addData("Right Motor Status",
                rightDisconnected ? "CHECK CONNECTION" : "CONNECTED");
        telemetry.update();
    }


    // =====================================================
    // HELPER METHODS
    // =====================================================

    // Normalize an angle to -180 to +180 degrees
    private double normalizeDegrees(double degrees) {

        return ((degrees + 270) % 360 + 360) % 360 - 180;
    }

}
