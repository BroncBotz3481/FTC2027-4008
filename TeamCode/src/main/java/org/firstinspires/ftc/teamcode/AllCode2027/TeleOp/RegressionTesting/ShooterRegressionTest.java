package org.firstinspires.ftc.teamcode.AllCode2027.TeleOp.RegressionTesting;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.AllCode2027.TeleOp.HwMap;

@TeleOp(name = "Shooter Regression Test", group = "Testing")
public class ShooterRegressionTest extends OpMode {

    private double kS = 0.05, kV = 0.000149, kP = 0.0025;

    HwMap hwMap = new HwMap();
    private Follower follower;

    private PoseFactory poseFactory;






    // Class-level variables so they persist across loop() cycles
    private double targetVelocity = 1000;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    public void setmotorRpm(double targetRpm) {
        double error = targetRpm - hwMap.PollenShooterRight.getVelocity();
        double ff = (kV * targetRpm) + kS;
        double fb = error * kP;
        double power = ff + fb;

        hwMap.PollenShooterRight.setPower(power);
        hwMap.PollenShooterLeft.setPower(power);
    }

    @Override
    public void init() {
        hwMap.Map(hardwareMap);
        telemetry.addData("Status", "Initialized. Ready to test.");
    }

    @Override
    public void loop() {
        boolean currentDpadUp = gamepad1.dpad_up;
        boolean currentDpadDown = gamepad1.dpad_down;

        // Add 50 on a single press of D-Pad Up
        if (currentDpadUp && !lastDpadUp) {
            targetVelocity += 20;
        }

        if(gamepad2.a){
            Pose corner = new Pose(6,8,Math.toRadians(180));
            follower.setPose(corner);
        }

        // Subtract 50 on a single press of D-Pad Down
        if (currentDpadDown && !lastDpadDown) {
            targetVelocity -= 20;
        }

        if(gamepad1.y){
            hwMap.HoodPollen.setPosition(0.665);
        } else if (gamepad1.right_trigger > 0.2) {
            hwMap.intakeMain1.setPower(hwMap.intakePower);
            hwMap.intakeMain2.setPower(hwMap.intakePower);
        }
        else if(gamepad1.left_trigger > 0.2){
            hwMap.intakeMain1.setPower(hwMap.intakeSpitPower);
            hwMap.intakeMain2.setPower(hwMap.intakeSpitPower);

        }
        else {
            hwMap.intakeMain1.setPower(hwMap.intakePowerZero);
            hwMap.intakeMain2.setPower(hwMap.intakePowerZero);
        }

        // Optional: Press A to reset back to 1000, or B to stop (0)
        if (gamepad1.a) {
            targetVelocity = 1000;
        } else if (gamepad1.b) {
            targetVelocity = 0;
        }

        // Save button states for the next loop
        lastDpadUp = currentDpadUp;
        lastDpadDown = currentDpadDown;

        // Continuously apply the target velocity and PIDF loop
        setmotorRpm(targetVelocity);

        // Read current velocities
        double rightVel = hwMap.PollenShooterRight.getVelocity();
        double leftVel = hwMap.PollenShooterLeft.getVelocity();


        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading()
        );
        ManualDrive.driveOrHold(follower, powers);
        follower.update();


        follower.update();
        Pose robotPose = follower.pose();
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));

        telemetry.addData("Target Velocity", targetVelocity);
        telemetry.addData("Right Velocity", "%.1f", rightVel);
        telemetry.addData("Left Velocity", "%.1f", leftVel);
        telemetry.addData("Right Error", "%.1f", targetVelocity - rightVel);
        telemetry.addData("Controls", "Up: +50 | Down: -50 | A: 1000 | B: Stop");
    }
}
