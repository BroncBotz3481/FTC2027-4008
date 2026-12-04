
package org.firstinspires.ftc.teamcode.pedro.Turret;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.pedro.TeleOp.HwMap;
import org.firstinspires.ftc.teamcode.pedro.TuningStuff.Constants;

@TeleOp(name = "Auto Aim Test")
public class AutoAimTest extends OpMode {

    // ---------------------------------------------------------
    // ALLIANCE SELECTION
    // ---------------------------------------------------------

    // true = Red Alliance
    // false = Blue Alliance
    private boolean isRedAlliance = true;


    // ---------------------------------------------------------
    // HARDWARE AND PEDRO PATHING
    // ---------------------------------------------------------

    HwMap hwMap = new HwMap();

    private Follower follower;

    private final PoseFactory p = PoseFactory.degrees();

    // Starting position of the robot
    private final Pose startPose = p.of(59, 8, 270);



    // These variables hold whichever hive the robot is currently tracking.
    private double hiveX;
    private double hiveY;


    // ---------------------------------------------------------
    // TURRET TUNING
    // ---------------------------------------------------------

    // Turret proportional constant
    private double kPTurret = 0.000253;

    // How close the turret must be to its target before stopping
    private double tolerance = 100;

    // Current turret encoder position
    private double curPositionTurret = 0;

    // Calculated angle to the hive
    private double calculatedAngle = 0;

    // Target angle relative to the robot
    private double turnAngle = 0;


    // ---------------------------------------------------------
    // SHOOTER TUNING
    // ---------------------------------------------------------

    private double kS = 0.05;
    private double kV = 0.000151;




    // ---------------------------------------------------------
    // INITIALIZATION
    // ---------------------------------------------------------

    @Override
    public void init() {

        // Map all hardware
        hwMap.Map(hardwareMap);

        // Initialize PedroPathing
        follower = Constants.create(hardwareMap);

        follower.update();

        // Set the robot's starting pose
        follower.setPose(startPose);
        hwMap.intakeMain2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        hwMap.intakeMain2.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);

        telemetry.addLine("Auto Aim Initialized");
        telemetry.addData("Alliance", isRedAlliance ? "Red" : "Blue");
        telemetry.update();
    }


    // ---------------------------------------------------------
    // MAIN LOOP
    // ---------------------------------------------------------

    @Override
    public void loop() {

        // Update PedroPathing
        follower.update();

        // Get the robot's current pose
        Pose robotPose = follower.pose();

        double currentX = robotPose.x();
        double currentY = robotPose.y();


        // -----------------------------------------------------
        // ALLIANCE AND HIVE SELECTION
        // -----------------------------------------------------

        // First, determine which side of the field the robot is on.
        // Then select the correct hive based on the alliance.

        if (isRedAlliance) {

            // RED ALLIANCE

            if (currentY < 72) {

                // Robot is below the centerline
                hiveX = 57.5;
                hiveY = 58;

            } else {

                // Robot is above or on the centerline
                hiveX = 57.5;
                hiveY = 86;
            }

        } else {

            // BLUE ALLIANCE

            if (currentY < 72) {

                // Robot is below the centerline
                hiveX = 84;
                hiveY = 58;

            } else {

                // Robot is above or on the centerline
                hiveX = 84;
                hiveY = 86;
            }
        }


        // -----------------------------------------------------
        // AUTO AIM ANGLE CALCULATION
        // -----------------------------------------------------

        // Calculate the difference between the hive and robot positions.
        double dx = hiveX - currentX;
        double dy = hiveY - currentY;

        // Calculate the absolute angle from the robot to the hive.
        calculatedAngle = Math.toDegrees(Math.atan2(dy, dx));

        // Get the robot's current heading in degrees.
        double heading = Math.toDegrees(robotPose.heading());

        // Your original turret starting-angle calculation.
        double turretStartingAngle = heading + 180;

        // Calculate the angle the turret needs to turn.
        // Normalize it so the result stays between -180 and +180.
        turnAngle = normalizeDegrees(calculatedAngle - turretStartingAngle);


        // -----------------------------------------------------
        // TURRET ENCODER CONTROL
        // -----------------------------------------------------

        // Encoder ticks per one degree of turret rotation.
        double ticksPerDegree = 16834 / 360.0;

        // Read the current turret encoder position.
        double curPos = hwMap.intakeMain2.getCurrentPosition();

        // Convert the desired turret angle into encoder ticks.
        double targetTicks = ticksPerDegree * turnAngle;

        // Calculate the difference between the target and current position.
        double errorTurret = targetTicks - curPos;

        // Proportional feedback.
        double turretPower = errorTurret * kPTurret;

        // Limit motor power to prevent commands outside [-1, 1].
        turretPower = clip(turretPower, -1, 1);

        // Move the turret until it reaches the target.
        if (Math.abs(errorTurret) > tolerance) {

            hwMap.turretservo1.setPower(turretPower);
            hwMap.turretservo2.setPower(turretPower);

        } else {

            // Stop the turret once it is within tolerance.
            hwMap.turretservo1.setPower(0);
            hwMap.turretservo2.setPower(0);
        }



        telemetry.addData("Alliance", isRedAlliance ? "Red" : "Blue");

        telemetry.addData("Robot X", currentX);
        telemetry.addData("Robot Y", currentY);
        telemetry.addData("Robot Heading", heading);

        telemetry.addLine("-------------------------");

        telemetry.addData("Selected Hive X", hiveX);
        telemetry.addData("Selected Hive Y", hiveY);

        telemetry.addData("Calculated Angle", calculatedAngle);
        telemetry.addData("Turret Angle", turnAngle);

        telemetry.addLine("-------------------------");

        telemetry.addData("Target Ticks", targetTicks);
        telemetry.addData("Current Encoder", curPos);
        telemetry.addData("Turret Error", errorTurret);
        telemetry.addData("Turret Power", turretPower);

        telemetry.addLine("-------------------------");


        telemetry.update();
    }


    // ---------------------------------------------------------
    // HELPER METHODS
    // ---------------------------------------------------------

    // Normalizes an angle into the range -180 to +180 degrees.
    private double normalizeDegrees(double degrees) {

        return ((degrees + 180) % 360 + 360) % 360 - 180;
    }


    // Keeps a value within a specified minimum and maximum.
    private double clip(double value, double min, double max) {

        return Math.max(min, Math.min(max, value));
    }
}