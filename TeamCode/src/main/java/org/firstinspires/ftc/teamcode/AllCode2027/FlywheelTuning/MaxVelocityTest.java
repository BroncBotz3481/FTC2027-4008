package org.firstinspires.ftc.teamcode.AllCode2027.FlywheelTuning;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp

@Disabled
public class MaxVelocityTest extends LinearOpMode {
    DcMotorEx motor,motor2;
    double currentVelocity;
    double maxVelocity = 6000;

    @Override
    public void runOpMode() {
        motor = hardwareMap.get(DcMotorEx.class, "PL");
        motor2 = hardwareMap.get(DcMotorEx.class, "PR");
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        waitForStart();

        while (opModeIsActive()) {
            motor.setPower(1);
            motor2.setPower(1);

            currentVelocity = motor.getVelocity();

            if (currentVelocity > maxVelocity) {
                maxVelocity = currentVelocity;
            }

            telemetry.addData("Current Velocity", currentVelocity);
            telemetry.addData("Maximum Velocity", maxVelocity);
            telemetry.update();
        }
    }
}

