package org.firstinspires.ftc.teamcode.Autos;
//region Imports (Expandable)

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.normalizeDegrees;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.TeleOp.HwMap;
import org.firstinspires.ftc.teamcode.TuningStuff.Constants;

//import org.firstinspires.ftc.teamcode.AllCode2027.TeleOp.OpModeStorage;

//endregion
//region Pedro and Class Start (Expandable)
@Autonomous(name = "LM3AllianceWallFastDoubleTip", group = "LM3")
public class LM3AllianceWallFastDoubleTip extends OpMode {
    public double TargetVelocity;
    public double power;
    private Follower follower;
    HwMap hwMap = new HwMap();
    private ElapsedTime IntakingPhaseTimer = new ElapsedTime();
    public boolean isRedAlliance = true;
    //region Timings (Expandable)
    private static final long shootingTime = 1600;
    private static final long speedUpTime = 2200;
    private static final long wallIntakeTime = 1500;
    private final double kPTurret = 0.000173;
    private final double kDTurret = 0.000013;
    private final double kSTurret = 0.053;
    private ElapsedTime timer = new ElapsedTime();
    //endregion
    //region Turret Tracking Variables (Expandable)
    public double hiveX = 0;
    public double hiveY = 0;
    public double tolerance = 100;
    private boolean turretGoHome = false; //NEEDS TESTING
    public double calculatedAngle = 0;
    public double turnAngle = 0;
    public double targetTicks = 0;
    public double curPos = 0;
    public double errorTurret = 0;
    public double turretPower = 0;
    public double lastError = 0;
    public final double ticksPerDegree = 16834 / 360.0;
    //endregion
    private double kS = 0.066, kV = 0.0001715, kP = 0.005;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    //endregion
    //region Poses and Control Points (Expandable)
    //  Start and Intaking ///////////////////////////////////////////
    private final Pose start = poseFactory.of(8, 14, 270);
    private final Pose toLineOfBalls = poseFactory.of(7.7, 10, 270);
    // Going to Other Side ///////////////////////////////
    private final Pose GoToOtherSide = poseFactory.of(27.58, 132.67, 90); //270
    private final Pose controlOtherSide1 = poseFactory.of(27.6803, 33.5262, 0);
    private final Pose controlOtherSide2 = poseFactory.of(13.6336, 100.1655, 0);
    // Flower ///////////////////////////////////////////
    private final Pose INTOTheFlower = poseFactory.of(46.67, 128, 90);
    private final Pose FlowerControl1 = poseFactory.of(32.9272, 91.2417, 0);
    private final Pose FlowerControl2 = poseFactory.of(47.8828, 113.138, 0);
    private final Pose flowerBackup = poseFactory.of(46.67, 123, 90); // 5 in. back

    // FLOWER TWO ////////////////////

    private final Pose headToFlower2 = poseFactory.of(17.4774, 46.5232, 180);
    private final Pose headtoFlowerControl1 = poseFactory.of(13.1541, 126.7487, 0);
    private final Pose headtoFlowerControl2 = poseFactory.of(42.6567, 42.6567, 0);

    // FLOWER BACKUP AND REENTER /////////////////////

    private final Pose flower2Backup = poseFactory.of(12.4774, 46.5232, 180); // 5 in. back

    //SHOOT AGAIN ////////////////////////
    private final Pose shootOnceMore = poseFactory.of(60.0388, 10.7112, 180);


    // Park ///////////////////////////////////////////////////
    private final Pose park = poseFactory.of(11.928, 122.5, 180);
    private final Pose parkControl = poseFactory.of(13.8118, 26.4021, 0);
    //endregion
    //region Paths (Expandable)
    private Path intakeWallBallsPath () {
        return Paths.line(start, toLineOfBalls) //return Paths.curve(start, toLineOfBallsControlPoint, toLineOfBalls)
                .constant(toLineOfBalls)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.7));
    }
//    public Path headOverPath () {
//        return Paths.curve(toLineOfBalls, controlOtherSide1, controlOtherSide2, GoToOtherSide)
//                .heading(
//                        Interpolator.piecewise()
//                                .until(0.7, Interpolator.linear(toLineOfBalls, toLineOfBalls)) // hold 270
//                                .until(1, Interpolator.linear(toLineOfBalls, GoToOtherSide))   // turn to 90
//                )
//                .with(Constants.foresightConfig.maxPathSpeed.at(1.0));
//    }


    public Path headOverPath () {
        return Paths.curve(toLineOfBalls, controlOtherSide1, controlOtherSide2, GoToOtherSide)
                .heading(holdThenTurn(270, 90, 0.55)) // hold 270 until 40%, then ease to 90
                .with(Constants.foresightConfig.maxPathSpeed.at(1.0));
    }

    private Interpolator holdThenTurn(double startDeg, double endDeg, double turnAt) {
        return (curve, t) -> {
            double s = Range.clip((t - turnAt) / (1 - turnAt), 0, 1);
            s = s * s * (3 - 2 * s);
            return Math.toRadians(startDeg + (endDeg - startDeg) * s);
        };
    }
    public Path firstIntoTheFlowerPath() {
        return Paths.curve(GoToOtherSide, FlowerControl1, FlowerControl2, INTOTheFlower).constant(INTOTheFlower)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.67));
    }
    public Path firstFlowerBackOutPath() {
        return Paths.line(INTOTheFlower, flowerBackup).constant(INTOTheFlower);
    }
    public Path firstFlowerGoAgainPath() {
        return Paths.line(flowerBackup, INTOTheFlower).constant(INTOTheFlower)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.67));
    }

//    public Path headToSecondFlower() {
//        return Paths.curve(INTOTheFlower, headtoFlowerControl1, headtoFlowerControl2, headToFlower2)
//                .heading(
//                        Interpolator.piecewise()
//                                .until(0.7, Interpolator.linear(INTOTheFlower, INTOTheFlower)) // hold 270
//                                .until(1, Interpolator.linear(INTOTheFlower, headToFlower2))   // turn to 90
//                )
//                .with(Constants.foresightConfig.maxPathSpeed.at(1.0));
//    }

    public Path headToSecondFlower() {
        return Paths.curve(INTOTheFlower, headtoFlowerControl1, headtoFlowerControl2, headToFlower2)
                .heading(holdThenTurn(90, 180, 0.55)) // hold 90 until 40%, then ease to 180
                .with(Constants.foresightConfig.maxPathSpeed.at(1.0));
    }

    public Path secondFlowerBackOutPath() {
        return Paths.line(headToFlower2, flower2Backup).constant(headToFlower2);
    }
    public Path secondFlowerGoAgainPath() {
        return Paths.line(flower2Backup, headToFlower2).constant(headToFlower2)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.67));
    }

    public Path shootOnceAgainPath() {
        return Paths.line(headToFlower2, shootOnceMore).constant(shootOnceMore);
    }


    public Path park() {
        return Paths.curve(shootOnceMore, parkControl, park).constant(park)
                .with(Constants.foresightConfig.maxPathSpeed.at(1.0));
    }
    //endregion
    //region Routines (Expandable)
    public Command TurretTrackingRoutine() {
        return Command.build()
                .setExecute(() -> {
                    Pose robotPose = follower.pose();
                    double x = robotPose.x();
                    double y = robotPose.y();
                    // Select hive based on alliance and robot Y
                    if (isRedAlliance) {
                        if (y < 72) {
                            hiveX = 57;
                            hiveY = 60;
                        } else {
                            hiveX = 58;
                            hiveY = 89;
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
                    double curPos = hwMap.intakeMain2.getCurrentPosition();

                    // Go to zero at the end of auto, otherwise aim at the hive
                    double targetTicks = turretGoHome ? 0 : ticksPerDegree * turnAngle; //NEEDS TESTING

                    // Be more precise when going to zero
                    double activeTolerance = turretGoHome ? 10 : tolerance; //NEEDS TESTING

                    double errorTurret = targetTicks - curPos;

                    double dt = timer.seconds();

                    double derivative = 0;

                    if (dt > 0.001) {
                        derivative = (errorTurret - lastError) / dt;
                    }

                    double turretPower = (errorTurret * kPTurret)
                            + (derivative * kDTurret)
                            + (Math.signum(errorTurret) * kSTurret);

                    lastError = errorTurret;
                    timer.reset();

                    turretPower = Range.clip(turretPower, -1, 1);

                    if (Math.abs(errorTurret) > activeTolerance) { //NEEDS TESTING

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
    private Command autoRoutine() {
        return sequential(

                // Preload
                FlowerUp,
                FastTargetVelocity,
                waitMs(speedUpTime),
                Shoot,

                // Wall intake
                parallel(
                        WallIntaking,
                        follow(follower, intakeWallBallsPath())
                ),
                NormalTargetVelocity,
                waitMs(150),
                // Drive to other side and shoot
                parallel(
                        WallIntaking,
                        follow(follower, headOverPath())
                ),
                FlowerDown,
                Shoot,
                CloseGate,
                IntakeOn,
                race(follow(follower, firstIntoTheFlowerPath()), waitMs(2500)),
                waitMs(300),
                race(follow(follower, firstFlowerBackOutPath()), waitMs(800)),
                race(follow(follower, firstFlowerGoAgainPath()), waitMs(1000)),
                waitMs(500),
                IntakeOff,
                Shoot,

// Second flower
                CloseGate,
                IntakeOn,
                race(follow(follower, headToSecondFlower()), waitMs(4000)),
                waitMs(300),
                race(follow(follower, secondFlowerBackOutPath()), waitMs(800)),
                race(follow(follower, secondFlowerGoAgainPath()), waitMs(1000)),
                waitMs(500),
                IntakeOff,

// Final shot
                follow(follower, shootOnceAgainPath()),
                Shoot,

                // Turret returns to zero while the robot parks
                parallel( //NEEDS TESTING
                        TurretHome, //NEEDS TESTING
                        follow(follower, park()) //NEEDS TESTING
                ) //NEEDS TESTING

        );
    }
    //endregion
    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        hwMap.Map(hardwareMap);
        hwMap.intakeMain2.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        hwMap.intakeMain2.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
//        OpModeStorage.turretZeroTicks = 0;
//        OpModeStorage.turretZeroedInAuto = true;
    }
    @Override
    public void start() {
        schedule(TurretTrackingRoutine());
        schedule(autoRoutine());
    }
    @Override
    public void loop() {
        double currentVelocity = hwMap.PollenShooterRight.getVelocity();
        double error = TargetVelocity - currentVelocity;
        double ff = (kV * TargetVelocity) + kS;
        double fb = error * kP;
        power = fb + ff;
        // Flywheel runs the whole auto
        hwMap.PollenShooterLeft.setPower(power);
        hwMap.PollenShooterRight.setPower(power);
        follower.update();
        Scheduler.execute();
        // Add your other methods needed in the loop here
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Velo", hwMap.PollenShooterRight.getVelocity());
        telemetry.addData("target_Velo", TargetVelocity);
        telemetry.addData("Turret Going Home", turretGoHome); //NEEDS TESTING
        telemetry.addData("Turret Ticks", hwMap.intakeMain2.getCurrentPosition()); //NEEDS TESTING
    }
    //region Commands (Expandable)
    Command Simple_Intaking_Routine() {
        return Command.build()
                .setStart(() -> {
                    IntakingPhaseTimer.reset();
                })
                .setExecute(() -> {
                    hwMap.intakeMain1.setPower(hwMap.intakePower);
                    hwMap.intakeMain2.setPower(hwMap.intakePower);
                })
                .setDone(() -> IntakingPhaseTimer.milliseconds() >= shootingTime)
                .setEnd(endCondition -> {
                    hwMap.intakeMain1.setPower(0);
                    hwMap.intakeMain2.setPower(0);
                });
    }
    Command WallIntake() {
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
                .setDone(() -> IntakingPhaseTimer.milliseconds() >= wallIntakeTime)
                .setEnd(endCondition -> {
                    hwMap.intakeMain1.setPower(0);
                    hwMap.intakeMain2.setPower(0);
                });
    }
    //endregion
    //region Instants (Expandable)
    Command OpenGate = instant(
            () -> hwMap.gatePollen.setPosition(hwMap.gatePollenOpenPos)
    );
    Command CloseGate = instant(
            () -> hwMap.gatePollen.setPosition(hwMap.gatePollenClosePos)
    );
    Command FlowerUp = instant(
            () -> hwMap.flowerIntake.setPosition(hwMap.flowerIntakeBasePos)
    );
    Command FlowerDown = instant(
            () -> hwMap.flowerIntake.setPosition(hwMap.flowerIntakeIntakingPos)
    );
    Command IntakeOn = instant(() -> {
        hwMap.intakeMain1.setPower(hwMap.intakePower);
        hwMap.intakeMain2.setPower(hwMap.intakePower);
    });
    Command IntakeOff = instant(() -> {
        hwMap.intakeMain1.setPower(0);
        hwMap.intakeMain2.setPower(0);
    });
    Command FastTargetVelocity = instant(
            () -> TargetVelocity = 1200
    );
    Command NormalTargetVelocity = instant(
            () -> TargetVelocity = 1170
    );
    // Sends the turret to its zero position (does NOT reset the encoder)
    Command TurretHome = instant( //NEEDS TESTING
            () -> turretGoHome = true //NEEDS TESTING
    ); //NEEDS TESTING
    //endregion
    //region Parallel Commands (Expandable)
    Command Shoot = parallel(
            OpenGate,
            Simple_Intaking_Routine()
    );
    Command WallIntaking = parallel(
            WallIntake()
    );
    //endregion
    @Override
    public void stop() {
        hwMap.PollenShooterLeft.setPower(0);
        hwMap.PollenShooterRight.setPower(0);
        OpModeStorage.autonomousEndPose = follower.pose();
    }
}