package org.firstinspires.ftc.teamcode.pedro.Autos;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.TeleOp.HwMap;
import org.firstinspires.ftc.teamcode.pedro.TuningStuff.Constants;

@Autonomous(name = "firstAuto", group = "Autonomous")
public class firstAuto extends OpMode {

    public double  TargetVelocity = 1160;
    public double power;


    private Follower follower;
    HwMap hwMap = new HwMap();
    private ElapsedTime shooterTimer = new ElapsedTime();
    private ElapsedTime IntakingPhaseTimer = new ElapsedTime();
    private ElapsedTime FlowerTimer = new ElapsedTime();



    //  private ElapsedTime gatetimer = new ElapsedTime();
  private double kS = 0.066, kV = 0.0001715, kP = 0.005;
    double calculatedPower;


    private final PoseFactory poseFactory = PoseFactory.degrees();
    //redalliance poses
    private final Pose start = poseFactory.of(58, 8, 270);
  //  private final Pose corner = poseFactory.of(11, 8, 180);

    private final Pose toLineOfBalls = poseFactory.of(6, 10.5, 270);
    private final Pose toLineOfBallsControlPoint = poseFactory.of(29, 47, 0);

    private final Pose BackItUp_LineofBalls = poseFactory.of(6, 18.5, 270);
    private final Pose IntakeBallsAgain = poseFactory.of(6, 10.5, 270);
    private final Pose poseAtWallIntakingEnd = poseFactory.of(6, 10.5, 270);
    private final Pose GoToOtherSide = poseFactory.of(36.5, 11.5, 90);
    private final Pose AlignToTheWall = poseFactory.of(58.5, 132, 90);
    private final Pose ToFlower = poseFactory.of(46.5, 125, 90);

    private final Pose IntoTheFlower1 = poseFactory.of(47, 128.5, 90);
    private final Pose ComeBackToIntakeAgainFlower = poseFactory.of(46.5, 124, 90);
    private final Pose IntakeAgainFlower = poseFactory.of(46.5, 128, 90);
    private final Pose AlignToWallPostFlower = poseFactory.of(58, 131, 90);






    private Path startToWallIntake() {
        return Paths.curve(start, toLineOfBallsControlPoint, toLineOfBalls).
                constant(toLineOfBalls)
        .with(Constants.foresightConfig.maxPathSpeed.at(0.7));

    }
    private Path ComeBackToIntakeAgain(){
        return Paths.line(toLineOfBalls, BackItUp_LineofBalls).constant(BackItUp_LineofBalls);

    }
    private Path IntakeWallPart2(){
        return Paths.line(BackItUp_LineofBalls, IntakeBallsAgain).constant(IntakeBallsAgain);
    }

    public Path GoingToShooterPt2() {
        return Paths.line(poseAtWallIntakingEnd, GoToOtherSide).linear(poseAtWallIntakingEnd, GoToOtherSide);
    }

    public Path AlignToShootPt2() {
        return Paths.line(GoToOtherSide, AlignToTheWall).constant(AlignToTheWall);
    }

    public Path AlignWall() {
        return Paths.line(GoToOtherSide, AlignToTheWall).constant(AlignToTheWall);
    }

    public Path AlignToFlower() {
        return Paths.line(AlignToTheWall, ToFlower).constant(ToFlower);
    }

    public Path IntoTheFlower() {
        return Paths.line(IntoTheFlower1, ComeBackToIntakeAgainFlower).constant(ComeBackToIntakeAgainFlower)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.5));

    }

    public Path BackFromFlower() {
        return Paths.line(ComeBackToIntakeAgainFlower, IntakeAgainFlower).constant(IntakeAgainFlower)
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.5));

    }

    public Path IntakeFlowerPart2() {
        return Paths.line(IntakeAgainFlower, IntakeAgainFlower).constant(IntakeAgainFlower)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.5));

    }

    public Path AlignToShootPart3() {
        return Paths.line(IntakeAgainFlower, AlignToWallPostFlower).constant(AlignToWallPostFlower);
    }

    private Command autoRoutine() {
        return sequential(
                OpenGate,
                 FlowerUp,
                 Pollen_Shooting_Routine(),
                Shoot,
                 parallel(
                        WallIntaking,
                follow(follower, startToWallIntake())
                ),
                parallel(
                        WallIntaking,
                        follow(follower, ComeBackToIntakeAgain())

                ),
                parallel(
                        WallIntaking,
                        follow(follower, IntakeWallPart2())

                ),
                follow(follower,GoingToShooterPt2()),
               follow(follower,AlignToShootPt2()),
               CloseGate,
                parallel(
                        Pollen_Shooting_Routine(),
                        OpenGate
                        ),
               Shoot,
                follow(follower, AlignWall()),
                follow(follower, AlignToFlower()),

               parallel(
                       follow(follower,IntoTheFlower()),
                       Flower_Intaking()

               ),

                        follow(follower,BackFromFlower()),

                parallel(
                        follow(follower,IntakeFlowerPart2()),
                        Flower_Intaking()
                ),


                parallel(
                        follow(follower,AlignToShootPart3()),
                        FlowerUp
                ),


                parallel(
                        Pollen_Shooting_Routine(),
                        OpenGate
                ),
                Shoot


                );
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        hwMap.Map(hardwareMap);
        hwMap.intakeMain2.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        hwMap.intakeMain2.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        OpModeStorage.turretZeroTicks = 0;
        OpModeStorage.turretZeroedInAuto = true;


    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }


    @Override
    public void loop() {
        double currentVelocity = hwMap.PollenShooterRight.getVelocity();
        double error = TargetVelocity - currentVelocity;
        double ff = (kV * TargetVelocity) + kS;
        double fb = error * kP;
          power = fb+ff;



        follower.update();


        Scheduler.execute();
        // add your other methods needed in the loop here
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Velo", hwMap.PollenShooterRight.getVelocity());


    }






    public Command Flower_Intaking() {
        return Command.build()

                .setStart(() -> {
                    FlowerTimer.reset();
                })

                .setExecute(() -> {
                    hwMap.gatePollen.setPosition(hwMap.gatePollenClosePos);
                    hwMap.flowerIntake.setPosition(hwMap.flowerIntakeIntakingPos);
                    hwMap.intakeMain1.setPower(hwMap.intakePower);
                    hwMap.intakeMain2.setPower(hwMap.intakePower);
                })

                .setDone(() -> FlowerTimer.milliseconds() >= 1500)

                .setEnd(endCondition -> {

                    hwMap.intakeMain1.setPower(hwMap.intakePower);
                    hwMap.intakeMain2.setPower(hwMap.intakePower);

                })

                .requiring(
                        hwMap.PollenShooterLeft,
                        hwMap.PollenShooterRight,
                        hwMap.gatePollen
                );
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
                .setDone(() -> IntakingPhaseTimer.milliseconds() >= 1500)
                .setEnd(endCondition -> {
                    hwMap.intakeMain1.setPower(0);
                    hwMap.intakeMain2.setPower(0);
                });
    }


    Command OpenGate = instant(() -> hwMap.gatePollen.setPosition(hwMap.gatePollenOpenPos));
    Command CloseGate = instant(() -> hwMap.gatePollen.setPosition(hwMap.gatePollenClosePos));
    Command FlowerUp = instant(() -> hwMap.flowerIntake.setPosition(hwMap.flowerIntakeBasePos));
    Command FlowerDown = instant(() -> hwMap.flowerIntake.setPosition(hwMap.flowerIntakeIntakingPos));

    Command Shoot = parallel(
            OpenGate,
            Pollen_Shooting_Routine(),
            Simple_Intaking_Routine()
    );
    Command WallIntaking = parallel(
            WallIntake()

    );

    @Override
    public void stop() {
        OpModeStorage.autonomousEndPose = follower.pose(); //saves your position in that file
    }





}

