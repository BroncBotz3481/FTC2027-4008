
package org.firstinspires.ftc.teamcode.AllCode2027.Junk.BackupTeleOps;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.AllCode2027.TuningStuff.Constants;
import org.firstinspires.ftc.teamcode.AllCode2027.TeleOp.HwMap;

@TeleOp(name = "TeleOp+turret", group = "TeleOp")

public class TeleOpWTurret extends OpMode {

    // true = Red Alliance
    // false = Blue Alliance
    private boolean isRedAlliance = true;


    // ---------------------------------------------------------
    // HARDWARE AND PEDRO PATHING
    // ---------------------------------------------------------

    HwMap hwMap = new HwMap();

    private Follower follower;

    private final PoseFactory p = PoseFactory.degrees();

    // Pose used when pressing gamepad1 Y
    private final Pose resetPose = p.of(132.5, 8.2, 180);


    // ---------------------------------------------------------
    // HIVE COORDINATES
    // ---------------------------------------------------------

    // These are the coordinates from your AutoAimTest.

    private double hiveX = 0;
    private double hiveY = 0;


    // ---------------------------------------------------------
    // TURRET TUNING
    // ---------------------------------------------------------

    private double kPTurret = 0.000253;

    // How close the turret must be to its target before stopping
    private double tolerance = 100;

    private double calculatedAngle = 0;
    private double turnAngle = 0;


    // ---------------------------------------------------------
    // SHOOTER TUNING
    // ---------------------------------------------------------

    private double kS = 0.05;
    private double kV = 0.000151;
    private double kP = 0.0025;

    private double TargetVelocity = 1250;


    // ---------------------------------------------------------
    // INITIALIZATION
    // ---------------------------------------------------------

    @Override
    public void init() {

        // Map all hardware
        hwMap.Map(hardwareMap);

        // Initialize PedroPathing
        follower = Constants.create(hardwareMap);


        // Original servo starting positions
        // hwMap.gatePollen.setPosition(hwMap.gatePollenOpenPos);
        // hwMap.gateNectar.setPosition(hwMap.gateNectarOpenPos);
        // hwMap.turretservo1.setPosition(hwMap.turretServo1InspectionPos);
        // hwMap.turretservo2.setPosition(hwMap.turretServo2InspectionPos);
        // hwMap.flowerIntake.setPosition(hwMap.flowerIntakeInspectionPos);
        // hwMap.HoodNectar.setPosition(hwMap.NectarHoodDefaultPose);
        // hwMap.HoodPollen.setPosition(hwMap.PollenHoodDefaultPose);

        //hwMap.HoodPollen.setPosition(hwMap.PollenHoodIncrementPose);
       // hwMap.HoodNectar.setPosition(hwMap.NectarHoodIncrementPose);
        hwMap.intakeMain2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        hwMap.intakeMain2.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);

        telemetry.addLine("TeleOp Initialized");
        telemetry.addData("Alliance", isRedAlliance ? "Red" : "Blue");
        telemetry.update();
    }


    // ---------------------------------------------------------
    // MAIN LOOP
    // ---------------------------------------------------------

    @Override
    public void loop() {

        // -----------------------------------------------------
        // FIELD-CENTRIC DRIVE
        // -----------------------------------------------------

        // Get the current heading for field-centric driving.
        double driveHeading = follower.pose().heading();

        DrivePowers powers = ManualDrive.fieldCentric(
                gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                driveHeading
        );

        // Send driving commands to PedroPathing.
        follower.manual(powers);


        // Reset PedroPathing pose when pressing Y.
        if (gamepad1.y) {
            follower.setPose(resetPose);
        }

        // Update PedroPathing.
        // Only call follower.update() once per loop.
        follower.update();

        // Get the updated robot pose.
        Pose robotPose = follower.pose();

        double x = robotPose.x();
        double y = robotPose.y();


        // -----------------------------------------------------
        // ALLIANCE AND HIVE SELECTION
        // -----------------------------------------------------

        // Select the correct hive based on alliance and robot Y.

        if (isRedAlliance) {

            // RED ALLIANCE

            if (y < 72) {

                hiveX = 57.5;
                hiveY = 58;

            } else {

                hiveX = 57.5;
                hiveY = 86;
            }

        } else {

            // BLUE ALLIANCE

            if (y < 72) {

                hiveX = 84;
                hiveY = 58;

            } else {

                hiveX = 84;
                hiveY = 86;
            }
        }


        // -----------------------------------------------------
        // AUTO AIM ANGLE CALCULATION
        // -----------------------------------------------------

        // Difference between hive and robot positions.
        double dx = hiveX - x;
        double dy = hiveY - y;

        // Calculate absolute angle from robot to hive.
        calculatedAngle = Math.toDegrees(Math.atan2(dy, dx));

        // Convert robot heading to degrees.
        double heading = Math.toDegrees(robotPose.heading());

        // Your original turret starting-angle calculation.
        double turretStartingAngle = heading + 180;

        // Calculate the angle the turret needs to turn.
        turnAngle = normalizeDegrees(calculatedAngle - turretStartingAngle);


        // -----------------------------------------------------
        // TURRET ENCODER CONTROL
        // -----------------------------------------------------

        // Encoder ticks per degree of turret rotation.
        double ticksPerDegree = 16834 / 360.0;

        // Read current turret encoder position.
        double curPos = hwMap.intakeMain2.getCurrentPosition();

        // Convert target angle into encoder ticks.
        double targetTicks = ticksPerDegree * turnAngle;

        // Calculate error between target and current position.
        double errorTurret = targetTicks - curPos;

        // Proportional feedback.
        double turretPower = errorTurret * kPTurret;

        // Keep power between -1 and 1.
        turretPower = clip(turretPower, -1, 1);

        // Move turret toward target.
        if (Math.abs(errorTurret) > tolerance) {

            hwMap.turretservo1.setPower(turretPower);
            hwMap.turretservo2.setPower(turretPower);

        } else {

            // Stop turret when it reaches the target.
            hwMap.turretservo1.setPower(0);
            hwMap.turretservo2.setPower(0);
        }

        // -----------------------------------------------------
        // GAMEPAD 1 - ALLIANCE SELECTION
        // -----------------------------------------------------
        if (gamepad1.x) {
            isRedAlliance = false; // Blue alliance
        }

        if (gamepad1.b) {
            isRedAlliance = true; // Red alliance
        }

        // -----------------------------------------------------
        // GAMEPAD 1 - INTAKE
        // -----------------------------------------------------

        if (gamepad1.right_trigger > 0.2) {

            // Intake
            hwMap.intakeMain1.setPower(hwMap.intakePower);
            hwMap.intakeMain2.setPower(hwMap.intakePower);

        } else if (gamepad1.left_trigger > 0.2) {

            // Reverse intake / spit out
            hwMap.intakeMain1.setPower(hwMap.intakeSpitPower);
            hwMap.intakeMain2.setPower(hwMap.intakeSpitPower);

        } else {

            // Stop intake
            hwMap.intakeMain1.setPower(0);
            hwMap.intakeMain2.setPower(0);
        }



        // -----------------------------------------------------
        // GAMEPAD 1 - FLOWER INTAKE
        // -----------------------------------------------------

        if (gamepad1.left_bumper) {

            hwMap.flowerIntake.setPosition(hwMap.flowerIntakeIntakingPos);

        } else if (gamepad1.right_bumper) {

            hwMap.flowerIntake.setPosition(hwMap.flowerIntakeBasePos);

        } else if (gamepad1.dpad_up) {

            hwMap.flowerIntake.setPosition(hwMap.flowerIntakeInspectionPos);
        }


        // -----------------------------------------------------
        // GAMEPAD 2 - POLLEN GATE
        // -----------------------------------------------------

        if (gamepad2.right_bumper) {

            hwMap.gatePollen.setPosition(hwMap.gatePollenOpenPos);
        }

        if (gamepad2.left_bumper) {

            hwMap.gatePollen.setPosition(hwMap.gatePollenClosePos);
        }


        // -----------------------------------------------------
        // GAMEPAD 2 - POLLEN HOOD
        // -----------------------------------------------------

        if (gamepad2.dpad_up) {

            hwMap.HoodPollen.setPosition(0.9);
        }

        if (gamepad2.dpad_down) {

            hwMap.HoodPollen.setPosition(1);
        }


        // -----------------------------------------------------
        // SHOOTER VELOCITY CONTROL
        // -----------------------------------------------------

        // Read current shooter velocity.
        double currentVelocity = hwMap.PollenShooterRight.getVelocity();

        // Calculate velocity error.
        double error = TargetVelocity - currentVelocity;

        // Feedforward.
        double ff = (kV * TargetVelocity) + kS;

        // Feedback.
        double fb = error * kP;

        // Final shooter power.
        double power = ff + fb;


        // Press B on gamepad 2 to run shooter.
        if (gamepad2.b) {

            hwMap.PollenShooterLeft.setPower(power);
            hwMap.PollenShooterRight.setPower(power);

        } else {

            hwMap.PollenShooterRight.setPower(0);
            hwMap.PollenShooterLeft.setPower(0);
        }


        // -----------------------------------------------------
        // TELEMETRY
        // -----------------------------------------------------

        telemetry.addLine("------ ALLIANCE ------");

        telemetry.addData("Alliance", isRedAlliance ? "Red" : "Blue");

        telemetry.addLine("------ ROBOT POSITION ------");

        telemetry.addData("X", x);
        telemetry.addData("Y", y);
        telemetry.addData("Heading", heading);

        telemetry.addLine("------ AUTO AIM ------");

        telemetry.addData("Selected Hive X", hiveX);
        telemetry.addData("Selected Hive Y", hiveY);
        telemetry.addData("Calculated Angle", calculatedAngle);
        telemetry.addData("Turret Angle", turnAngle);

        telemetry.addData("Target Ticks", targetTicks);
        telemetry.addData("Current Encoder", curPos);
        telemetry.addData("Turret Error", errorTurret);
        telemetry.addData("Turret Power", turretPower);

        telemetry.addLine("------ SHOOTER ------");

        telemetry.addData("Left Velocity", hwMap.PollenShooterLeft.getVelocity());
        telemetry.addData("Right Velocity", currentVelocity);
        telemetry.addData("Target Velocity", TargetVelocity);
        telemetry.addData("Shooter Power", power);

        telemetry.update();
    }


    // ---------------------------------------------------------
    // HELPER METHODS
    // ---------------------------------------------------------

    // Normalize an angle into the range -180 to +180 degrees.
    private double normalizeDegrees(double degrees) {

        return ((degrees + 180) % 360 + 360) % 360 - 180;
    }


    // Keep a value within a minimum and maximum.
    private double clip(double value, double min, double max) {

        return Math.max(min, Math.min(max, value));
    }
}