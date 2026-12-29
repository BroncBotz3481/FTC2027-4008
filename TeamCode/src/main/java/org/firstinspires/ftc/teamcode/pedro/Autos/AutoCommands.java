package org.firstinspires.ftc.teamcode.pedro.Autos;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.pedro.TeleOp.HwMap;



public class AutoCommands  {

    private Follower follower;


    public AutoCommands(Follower follower, HwMap hwMap) {
        this.follower = follower;
        this.hwMap = hwMap;
    }



    public  ElapsedTime shooterTimer = new ElapsedTime();
    public ElapsedTime intakeTimer = new ElapsedTime();
    public ElapsedTime IntakingPhaseTimer = new ElapsedTime();




    public boolean isRedAlliance = true;

    public double hiveX = 0;
    public double hiveY = 0;

    public double kPTurret = 0.000253;
    public double tolerance = 100;

    public double calculatedAngle = 0;
    public double turnAngle = 0;

    public double targetTicks = 0;
    public double curPos = 0;
    public double errorTurret = 0;
    public double turretPower = 0;

    public final double ticksPerDegree = 16834 / 360.0;

    public double kS = 0.066, kV = 0.0001715, kP = 0.005;
    public double power;

    public double TargetVelocity = 1160;

    public ElapsedTime GateTimer = new ElapsedTime();

    HwMap hwMap = new HwMap();

    double curVelo = hwMap.PollenShooterRight.getVelocity();

    double error;


    //  private HwMap hwMap;





    public Command Pollen_Shooting_Routine() {
        return Command.build()

                .setStart(() -> {

                })

                .setExecute(() -> {
                    double currentVelocity = hwMap.PollenShooterRight.getVelocity();

                    double ff = (kV * TargetVelocity) + kS;
                    double fb = error * kP;

                    power = fb + ff;

                    hwMap.PollenShooterLeft.setPower(power);
                    hwMap.PollenShooterRight.setPower(power);
                })

                .setDone(() -> {
                    double error = TargetVelocity - hwMap.PollenShooterRight.getVelocity();
                    return Math.abs(error) < 100;
                })

                .setEnd(endCondition -> {
                    hwMap.PollenShooterLeft.setPower(0);
                    hwMap.PollenShooterRight.setPower(0);
                })

                .requiring(
                        hwMap.PollenShooterLeft,
                        hwMap.PollenShooterRight,
                        hwMap.gatePollen
                );
    }


    public Command Simple_Intaking_Routine() {

        return Command.build()

                .setStart(() -> {
                    IntakingPhaseTimer.reset();
                })

                .setExecute(() -> {
                    hwMap.intakeMain1.setPower(hwMap.intakePower);
                    hwMap.intakeMain2.setPower(hwMap.intakePower);
                })

                .setDone(() -> IntakingPhaseTimer.milliseconds() >= 1250)

                .setEnd(endCondition -> {
                    hwMap.intakeMain1.setPower(0);
                    hwMap.intakeMain2.setPower(0);
                });
    }


    public Command WallIntake() {
        return Command.build()

                .setStart(() -> {
                    IntakingPhaseTimer.reset();
                    hwMap.gatePollen.setPosition(hwMap.gatePollenClosePos);

                    // hwMap.gateNectar.setPosition(hwMap.gateNectarClosePos);
                })

                .setExecute(() -> {
                    hwMap.intakeMain1.setPower(hwMap.intakePower);
                    hwMap.intakeMain2.setPower(hwMap.intakePower);
                })

                .setDone(() -> IntakingPhaseTimer.milliseconds() >= 1500)

                .setEnd(endCondition -> {
                    hwMap.intakeMain1.setPower(0);
                    hwMap.intakeMain2.setPower(0);
                });
    }


    public Command TurretTrackingRoutine() {


        return Command.build()

                .setExecute(() -> {

                    Pose robotPose = follower.pose();

                    double x = robotPose.x();
                    double y = robotPose.y();

                    // Select hive based on alliance and robot Y
                    if (isRedAlliance) {

                        if (y < 72) {
                            hiveX = 57.5;
                            hiveY = 58;
                        } else {
                            hiveX = 57.5;
                            hiveY = 86;
                        }

                    } else {

                        if (y < 72) {
                            hiveX = 84;
                            hiveY = 58;
                        } else {
                            hiveX = 84;
                            hiveY = 86;
                        }
                    }

                    // Calculate angle between robot and hive
                    double dx = hiveX - x;
                    double dy = hiveY - y;

                    calculatedAngle = Math.toDegrees(
                            Math.atan2(dy, dx)
                    );

                    // Get robot heading
                    double heading = Math.toDegrees(
                            robotPose.heading()
                    );

                    // Calculate turret target angle
                    double turretStartingAngle = heading + 180;

                    turnAngle = normalizeDegrees(
                            calculatedAngle - turretStartingAngle
                    );

                    // Convert target angle to encoder ticks
                    curPos = hwMap.intakeMain2.getCurrentPosition();

                    targetTicks = ticksPerDegree * turnAngle;

                    // Calculate turret error
                    errorTurret = targetTicks - curPos;

                    // PID proportional control
                    turretPower = errorTurret * kPTurret;

                    turretPower = clip(turretPower, -1, 1);

                    // Move turret
                    if (Math.abs(errorTurret) > tolerance) {

                        hwMap.turretservo1.setPower(turretPower);
                        hwMap.turretservo2.setPower(turretPower);

                    } else {

                        hwMap.turretservo1.setPower(0);
                        hwMap.turretservo2.setPower(0);
                    }
                })

                // Keep tracking for the entire autonomous
                .setDone(() -> false)

                .setEnd(endCondition -> {

                    hwMap.turretservo1.setPower(0);
                    hwMap.turretservo2.setPower(0);

                })

                .requiring(
                        hwMap.turretservo1,
                        hwMap.turretservo2
                );
    }

    // ---------------------------------------------------------
    // ANGLE AND POWER HELPERS
    // ---------------------------------------------------------

    private double normalizeDegrees(double degrees) {
        return ((degrees + 180) % 360 + 360) % 360 - 180;
    }

    private double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }


    public Command OpenGate = instant(
            () ->
                    hwMap.gatePollen.setPosition(hwMap.gatePollenOpenPos)
    );

    public Command CloseGate = instant(
            () -> hwMap.gatePollen.setPosition(hwMap.gatePollenClosePos)
    );

    public Command FlowerUp = instant(
            () -> hwMap.flowerIntake.setPosition(hwMap.flowerIntakeBasePos)
    );

    public Command FlowerDown = instant(
            () -> hwMap.flowerIntake.setPosition(hwMap.flowerIntakeIntakingPos)
    );
    public Command Shoot = parallel(

    OpenGate,
            Pollen_Shooting_Routine(),
            Simple_Intaking_Routine()
    );

    public Command WallIntaking = parallel(
            WallIntake()
    );



}