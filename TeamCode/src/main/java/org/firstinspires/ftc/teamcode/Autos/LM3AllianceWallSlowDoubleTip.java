package org.firstinspires.ftc.teamcode.Autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;

import static org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.normalizeDegrees;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.TeleOp.OpModeStorage;
import org.firstinspires.ftc.teamcode.TeleOp.HwMap;
import org.firstinspires.ftc.teamcode.TuningStuff.Constants;

@Autonomous(name = "LM3AllianceWallSlowDoubleTip", group = "LM3")
public class LM3AllianceWallSlowDoubleTip extends OpMode {

    public double TargetVelocity;
    public double BeginningTargetVelocity = 1200;
    public double power;

    private Follower follower;
    HwMap hwMap = new HwMap();

    private ElapsedTime shooterTimer = new ElapsedTime();
    private ElapsedTime IntakingPhaseTimer = new ElapsedTime();

    public boolean isRedAlliance = true;



    public double hiveX = 0;
    public double hiveY = 0;

    private double kPTurret = 0.000173;
    private double kDTurret = 0.000013;
    private double kSTurret = 0.053;
    public double tolerance = 100;

    private boolean turretGoHome = false; //NEEDS TESTING

    private ElapsedTime timer = new ElapsedTime();
    double lastError = 0;

    public double calculatedAngle = 0;
    public double turnAngle = 0;

    public double targetTicks = 0;
    public double curPos = 0;
    public double errorTurret = 0;
    public double turretPower = 0;

    public final double ticksPerDegree = 16834 / 360.0;

    // private ElapsedTime gatetimer = new ElapsedTime();

    private double kS = 0.066, kV = 0.0001715, kP = 0.005;
    public double finalCompensatedPower;

    private final PoseFactory poseFactory = PoseFactory.degrees();


    private final Pose start = poseFactory.of(8, 14, 270);

    private final Pose toLineOfBalls = poseFactory.of(7.7, 10, 270);
    private final Pose toLineOfBallsControlPoint = poseFactory.of(20, 29, 0);

    private final Pose BackItUp_LineofBalls = poseFactory.of(8, 18.5, 270);
    private final Pose IntakeBallsAgain = poseFactory.of(8, 10, 270);
    private final Pose poseAtWallIntakingEnd = poseFactory.of(6, 10.5, 270);

    private final Pose GoToOtherSide = poseFactory.of(27.58, 132.67, 90); //270

    private final Pose controlOtherSide1 = poseFactory.of(27.6803, 33.5262, 0);
    private final Pose controlOtherSide2 = poseFactory.of(13.6336, 100.1655, 0);
    private final Pose point1Control1 = poseFactory.of(47.3431, 32.9837, 0);
    private final Pose point1Control2 = poseFactory.of(6.8367, 100.4711, 0);
    private final Pose point1Control3 = poseFactory.of(28.19, 114.79, 0);
    private final Pose point1Control4 = poseFactory.of(61.163, 108.4107, 0);
    //    private final Pose GoToOtherSide = poseFactory.of(36.5, 11.5, 90);
//    private final Pose AlignToTheWall = poseFactory.of(58.5, 132, 90);
    private final Pose ToFlower = poseFactory.of(45.5, 110, 90);

    private final Pose flowerRedoControl = poseFactory.of(46.67, 122.51, 0);

    private final Pose Spin = poseFactory.of(42, 110, 90);

    private final Pose INTOTheFlower = poseFactory.of(46.67 , 128, 90); //lower

    private final Pose RedoINTOTheFlower = poseFactory.of(46.671 , 128, 90);

    private final Pose FlowerControl1 = poseFactory.of(32.9272, 91.2417, 0);
    private final Pose FlowerControl2 = poseFactory.of(47.8828, 113.138, 0);
    private final Pose AlignToWallPostFlower = poseFactory.of(58.5, 132, 90);


    private final Pose park= poseFactory.of(11.928, 122.5, 90);
    private final Pose parkcontrol = poseFactory.of(48.71, 98.76, 0);

    private Path startToWallIntake() {
        return Paths.line(start, toLineOfBalls) //return Paths.curve(start, toLineOfBallsControlPoint, toLineOfBalls)
                .constant(toLineOfBalls)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.7));
    }

    private Path ComeBackToIntakeAgain() {
        return Paths.line(toLineOfBalls, BackItUp_LineofBalls)
                .constant(BackItUp_LineofBalls)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.9));
    }

    private Path IntakeWallPart2() {
        return Paths.line(BackItUp_LineofBalls, IntakeBallsAgain)
                .constant(IntakeBallsAgain);

    }

//    public Path GoingToShooterPt2() {
//        return Paths.line(toLineOfBalls, GoToOtherSide).constant(GoToOtherSide)
//                .with(Constants.foresightConfig.maxPathSpeed.at(0.9));
//    }

//    public Path GoingToShooterPt2() {
//        return Paths.curve(toLineOfBalls, controlGoToOtherSide, GoToOtherSide).linear(start, GoToOtherSide);
//    }

    public Path GoingToShooterPt2() {
        return Paths.curve(toLineOfBalls, controlOtherSide1, controlOtherSide2, GoToOtherSide).linear(toLineOfBalls, GoToOtherSide)
                .with(Constants.foresightConfig.maxPathSpeed.at(1.0));
    }

    public Path AlignToFlower() {
        return Paths.line(GoToOtherSide, ToFlower)
                .constant(ToFlower);
    }

    public Path Spin() {
        return Paths.line(ToFlower, Spin)
                .linear(ToFlower,Spin);
    }

//    public Path IntoTheFlower() {
//        return Paths.line(Spin, INTOTheFlower)
//                .constant(INTOTheFlower)
//                .with(Constants.foresightConfig.maxPathSpeed.at(0.5));
//    }

    public Path IntoTheFlower() {
        return Paths.curve(GoToOtherSide, FlowerControl1, FlowerControl2, INTOTheFlower).constant(INTOTheFlower)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.67));
    }


    public Path flowerRedo () {
        return Paths.curve(INTOTheFlower, flowerRedoControl, RedoINTOTheFlower).constant(RedoINTOTheFlower);
    }

    public Path park() {
        return Paths.curve(INTOTheFlower, parkcontrol, park).constant(park);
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
                OpenGate,
                FlowerUp,
                FastTargetVelocity,
                Rev(),
                Shoot,

                parallel(
                        WallIntaking,
                        follow(follower, startToWallIntake())
                ),
                NormalTargetVelocity,
                waitMs(300),


                parallel(
                        WallIntaking,
                        follow(follower, GoingToShooterPt2())
                ),
                CloseGate,
                FlowerDown,

                parallel(
                        Rev(),
                        OpenGate
                ),
                Shoot,



                waitMs(500),
//                follow(follower, AlignToFlower()),
//                follow(follower,Spin()),




                parallel(
                        WallIntaking,
                        follow(follower,IntoTheFlower())
                ),

                parallel(
                        WallIntaking,
                        follow(follower,flowerRedo())
                ),


                //  OpenGate,
                parallel(
                        WallIntaking,
                        Rev()
                ),

                OpenGate,
                parallel(

                        WallIntaking,
                        Shoot
                ),

                // Turret returns to zero while the robot parks
                parallel( //NEEDS TESTING
                        TurretHome, //NEEDS TESTING
                        follow(follower,park()) //NEEDS TESTING
                ) //NEEDS TESTING


        );
    }


    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        hwMap.Map(hardwareMap);

        hwMap.intakeMain2.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        hwMap.intakeMain2.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        OpModeStorage.turretZeroTicks = 0;
        OpModeStorage.turretZeroedInAuto = true;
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


    public Command Pollen_Shooting_Routine() {
        return Command.build()

                .setStart(() -> {
                    shooterTimer.reset();
                })

                .setExecute(() -> {
                    hwMap.PollenShooterLeft.setPower(power);
                    hwMap.PollenShooterRight.setPower(power);
                })

                .setDone(() -> shooterTimer.milliseconds() >= 2900)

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

    public Command Rev() {
        return Command.build()

                .setStart(() -> {
                    shooterTimer.reset();
                })

                .setExecute(() -> {
                    hwMap.PollenShooterLeft.setPower(power);
                    hwMap.PollenShooterRight.setPower(power);
                })

                .setDone(() -> shooterTimer.milliseconds() >= 1500)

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


    Command Simple_Intaking_Routine() {

        return Command.build()

                .setStart(() -> {
                    IntakingPhaseTimer.reset();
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

                .setDone(() -> IntakingPhaseTimer.milliseconds() >= 2100)

                .setEnd(endCondition -> {
                    hwMap.intakeMain1.setPower(0);
                    hwMap.intakeMain2.setPower(0);
                });
    }

    Command FlowerIntake() {
        return Command.build()

                .setStart(() -> {
                    IntakingPhaseTimer.reset();
                    hwMap.gatePollen.setPosition(hwMap.gatePollenClosePos);

                    // hwMap.gateNectar.setPosition(hwMap.gateNectarClosePos);
                })

                .setExecute(() -> {
                    hwMap.intakeMain1.setPower(-0.6);
                    hwMap.intakeMain2.setPower(-0.6);
                })

                .setDone(() -> IntakingPhaseTimer.milliseconds() >= 2000)

                .setEnd(endCondition -> {
                    hwMap.intakeMain1.setPower(0);
                    hwMap.intakeMain2.setPower(0);
                });
    }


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





    Command Shoot = parallel(
            OpenGate,
            Pollen_Shooting_Routine(),
            Simple_Intaking_Routine()
    );

    Command WallIntaking = parallel(
            WallIntake()
    );

    Command FlowerIntaking = parallel(
            FlowerIntake()
    );




    @Override
    public void stop() {
        OpModeStorage.autonomousEndPose = follower.pose(); // Saves your position in that file
    }
}