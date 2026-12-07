
package org.firstinspires.ftc.teamcode.pedro.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.TeleOp.HwMap;

@Autonomous(name = "AutoScrimmage", group = "Autonomous")


public class AutoScrimmage extends LinearOpMode {

    private double kS = 0.05, kV = 0.000151, kP = 0.0025;



    double TargetVelocity = 1250;



    HwMap hwMap = new HwMap();
    @Override
    public void runOpMode() {
        hwMap.Map(hardwareMap);
        telemetry.update();

        waitForStart();

        double currentVelocity = hwMap.PollenShooterRight.getVelocity();
        double error = TargetVelocity - currentVelocity;
        double ff = (kV * TargetVelocity) + kS;
        double fb = error * kP;
        double power =  ff + fb;


        if (isStopRequested()) return;
//        hwMap.HoodPollen.setPosition(1);
        hwMap.flowerIntake.setPosition(hwMap.flowerIntakeInspectionPos);

        hwMap.flowerIntake.setPosition(hwMap.flowerIntakeBasePos);
        hwMap.gatePollen.setPosition(hwMap.gatePollenClosePos);
        //  hwMap.gateNectar.setPosition(hwMap.gateNectarClosePos);
        //  hwMap.HoodNectar.setPosition(hwMap.NectarHoodIncrementPose);
/// TODO: REV UP SHOOTERS
       hwMap.PollenShooterLeft.setPower(power);
       hwMap.PollenShooterRight.setPower(power);
        sleep(3000);
        hwMap.PollenShooterLeft.setPower(power);
        hwMap.PollenShooterRight.setPower(power);
        hwMap.intakeMain1.setPower(hwMap.intakePower);
        hwMap.intakeMain2.setPower(hwMap.intakePower);
        hwMap.gatePollen.setPosition(hwMap.gatePollenOpenPos);

        sleep(6000);
//TODO: FINISHED SHOOTING
        hwMap.intakeMain1.setPower(0);
        hwMap.intakeMain2.setPower(0);
        hwMap.PollenShooterLeft.setPower(0);
        hwMap.PollenShooterLeft.setPower(0);


        setDrivePower(-0.5, -0.5, -0.5, -0.5);
        sleep(1800);

        stopDrive();
    }

    private void setDrivePower(double fl, double fr,
                               double bl, double br) {
        hwMap.DriveLeftFront.setPower(fl);
        hwMap.DriveRightFront.setPower(fr);
        hwMap.DriveLeftBack.setPower(bl);
        hwMap.DriveRightBack.setPower(br);
    }
    private void stopDrive() {
        setDrivePower(0, 0, 0, 0);
    }
}
