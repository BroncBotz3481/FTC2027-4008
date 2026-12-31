
package org.firstinspires.ftc.teamcode.AllCode2027.TeleOp.LM2TeleOps;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.AllCode2027.TeleOp.HwMap;
import org.firstinspires.ftc.teamcode.AllCode2027.TuningStuff.Constants;
import org.firstinspires.ftc.teamcode.AllCode2027.TeleOp.RegressionTesting.InterpolatingDoubleTreeMap;

@TeleOp(name = "IDTM TeleOp No Turret")
public class IDTM_TeleOp_NoTurret extends OpMode {

    private boolean isRedAlliance = true;

    private double kS = 0.066;
    private double kV = 0.0001715;
    private double kP = 0.005;

    private double hiveX = 56.14;
    private double hiveY = 59.47;

    private Follower follower;

    private final PoseFactory p = PoseFactory.degrees();
    private final Pose resetPose = p.of(8, 133.5, 0);

    HwMap hwMap = new HwMap();

    private final InterpolatingDoubleTreeMap shooterMap =
            new InterpolatingDoubleTreeMap();

    @Override
    public void init() {

        follower = Constants.create(hardwareMap);
        hwMap.Map(hardwareMap);

        follower.setPose(p.of(11.928, 121.277, 90));
        follower.update();

        hwMap.intakeMain2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        hwMap.intakeMain2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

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

    @Override
    public void loop() {

        follower.update();

        Pose robotPose = follower.pose();

        double currentX = robotPose.x();
        double currentY = robotPose.y();

        // Alliance selection
        if (gamepad1.x) {
            isRedAlliance = false;
        }

        if (gamepad1.b) {
            isRedAlliance = true;
        }

        // Select hive coordinates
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

        // Shooter velocity control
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

        // Intake control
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

        // Flower intake position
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

        // Pollen gate control
        if (gamepad2.right_bumper) {
            hwMap.gatePollen.setPosition(
                    hwMap.gatePollenOpenPos
            );
        } else if (gamepad2.left_bumper) {
            hwMap.gatePollen.setPosition(
                    hwMap.gatePollenClosePos
            );
        }

        // Reset robot pose
        if (gamepad1.y) {
            follower.setPose(resetPose);
        }

        // Telemetry
        telemetry.addData("Robot X", currentX);
        telemetry.addData("Robot Y", currentY);
        telemetry.addData("Alliance", isRedAlliance ? "Red" : "Blue");
        telemetry.addData("Distance to Hive", distance);
        telemetry.addData("Target Velocity", targetVelocity);
        telemetry.addData(
                "Current Velocity",
                hwMap.PollenShooterRight.getVelocity()
        );

        telemetry.update();

        // Robot-centric drive control
        follower.manual(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );

        follower.update();
    }
}