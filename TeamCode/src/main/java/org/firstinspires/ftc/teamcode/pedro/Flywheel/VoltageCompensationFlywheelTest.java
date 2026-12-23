package org.firstinspires.ftc.teamcode.pedro.Flywheel;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.TeleOp.HwMap;

@TeleOp(name = "Flywheeel_VoltageCompTest", group = "Linear OpMode")

@Disabled

public class VoltageCompensationFlywheelTest extends LinearOpMode {



    HwMap hwMap = new HwMap();

    @Override
    public void runOpMode() {

        hwMap.Map(hardwareMap);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            hwMap.Map(hardwareMap);
            double currentVoltage = hwMap.voltageSensor.getVoltage();

            double targetPower = 0.0;

            if (gamepad1.a) {
                targetPower = 0.8;
            } else {
                targetPower = 0.0;
            }

            if (currentVoltage > 0) {
                double compensatedPower = targetPower * (hwMap.NOMINAL_VOLTAGE / currentVoltage);
                compensatedPower = Range.clip(compensatedPower, -1.0, 1.0);
                hwMap.PollenShooterRight.setPower(compensatedPower);
                hwMap.PollenShooterLeft.setPower(compensatedPower);
            } else {
                hwMap.PollenShooterRight.setPower(targetPower);
                hwMap.PollenShooterLeft.setPower(targetPower);
            }

            telemetry.addData("Battery Voltage", "%.2f V", currentVoltage);
            telemetry.addData("Requested Power", "%.2f", targetPower);
            telemetry.addData("Compensated Power", "%.2f", hwMap.PollenShooterLeft.getPower());
            telemetry.addData("Compensated Power Right","%.2f",hwMap.PollenShooterLeft.getPower());
            telemetry.update();
        }
    }
}