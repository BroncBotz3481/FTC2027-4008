package org.firstinspires.ftc.teamcode.pedro.Autos;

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

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.TeleOp.HwMap;
import org.firstinspires.ftc.teamcode.pedro.TuningStuff.Constants;

@Autonomous(name = "autoWithTrackingNew", group = "Autonomous")
public class autoWithTrackingNew extends OpMode {


    private AutoCommands autoCommands;



    public double TargetVelocity = 1160;

    private Follower follower;









    public double power;

    HwMap hwMap = new HwMap();

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Red alliance poses
    private final Pose start = poseFactory.of(34, 8, 270);

    // private final Pose corner = poseFactory.of(11, 8, 180);

    private final Pose toLineOfBalls = poseFactory.of(6, 10.5, 270);
    private final Pose toLineOfBallsControlPoint = poseFactory.of(29, 47, 0);

    private final Pose BackItUp_LineofBalls = poseFactory.of(6, 18.5, 270);
    private final Pose IntakeBallsAgain = poseFactory.of(6, 10.1, 270);
    private final Pose poseAtWallIntakingEnd = poseFactory.of(6, 10.5, 270);

    private final Pose GoToOtherSide = poseFactory.of(58.5, 132, 90);
    private final Pose point1Control1 = poseFactory.of(47.3431, 32.9837, 0);
    private final Pose point1Control2 = poseFactory.of(6.8367, 100.4711, 0);
    private final Pose point1Control3 = poseFactory.of(28.19, 114.79, 0);
    private final Pose point1Control4 = poseFactory.of(61.163, 108.4107, 0);
    //    private final Pose GoToOtherSide = poseFactory.of(36.5, 11.5, 90);
//    private final Pose AlignToTheWall = poseFactory.of(58.5, 132, 90);
    private final Pose ToFlower = poseFactory.of(46.5, 110, 90);

    private final Pose INTOTheFlower = poseFactory.of(46.5, 129, 90);
    private final Pose AlignToWallPostFlower = poseFactory.of(58.5, 132, 90);


    private final Pose park= poseFactory.of(11.928, 121.277, 90);
    private final Pose parkcontrol = poseFactory.of(61.3514, 108.7554, 0);


    private double kS = 0.066, kV = 0.0001715, kP = 0.005;


    private Path startToWallIntake() {
        return Paths.curve(start, toLineOfBallsControlPoint, toLineOfBalls)
                .constant(toLineOfBalls)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.9));
    }

    private Path ComeBackToIntakeAgain() {
        return Paths.line(toLineOfBalls, BackItUp_LineofBalls)
                .constant(BackItUp_LineofBalls);
    }

    private Path IntakeWallPart2() {
        return Paths.line(BackItUp_LineofBalls, IntakeBallsAgain)
                .constant(IntakeBallsAgain);
    }

    public Path GoingToShooterPt2() {

        return Paths.curve(IntakeBallsAgain, point1Control1, point1Control2, point1Control3, point1Control4, GoToOtherSide).linear(start, GoToOtherSide);
    }

//    public Path AlignToShootPt2() {
//        return Paths.line(GoToOtherSide, AlignToTheWall)
//                .constant(AlignToTheWall);
//    }
//
//    public Path AlignWall() {
//        return Paths.line(GoToOtherSide, AlignToTheWall)
//                .constant(AlignToTheWall);
//    }

    public Path AlignToFlower() {
        return Paths.line(GoToOtherSide, ToFlower)
                .constant(ToFlower);
    }

    public Path IntoTheFlower() {
        return Paths.line(ToFlower, INTOTheFlower)
                .constant(INTOTheFlower)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.65));
    }

    public Path OuttheFlower() {
        return Paths.line(INTOTheFlower, ToFlower)
                .constant(ToFlower);

    }

    public Path AlignToShootPart3() {
        return Paths.line(ToFlower, AlignToWallPostFlower)
                .constant(AlignToWallPostFlower);
    }

    public Path park() {
        return Paths.curve(AlignToWallPostFlower, parkcontrol, park).constant(park);
    }
    double calculatedPower;





    private Command autoRoutine() {
        return sequential(
                autoCommands.OpenGate,
                autoCommands.FlowerUp,
                autoCommands.Pollen_Shooting_Routine(),
                autoCommands.Shoot,
                autoCommands.OpenGate,
                autoCommands.Simple_Intaking_Routine(),

                parallel(
                        autoCommands.Simple_Intaking_Routine(),
                        autoCommands.WallIntaking,

                        follow(follower, startToWallIntake())



                ),

                parallel(
                        autoCommands.Simple_Intaking_Routine(),
                        autoCommands.WallIntaking,
                        follow(follower, ComeBackToIntakeAgain())
                ),

                parallel(
                        autoCommands.WallIntaking,
                        follow(follower, IntakeWallPart2())
                ),

                follow(follower, GoingToShooterPt2()),


                autoCommands.CloseGate,

                parallel(
                        autoCommands.Pollen_Shooting_Routine(),
                        autoCommands.OpenGate
                ),

                autoCommands.Shoot,

                waitMs(500),
                follow(follower,AlignToFlower()),
                autoCommands.FlowerDown,

                parallel(
                        autoCommands.WallIntaking,
                        follow(follower,IntoTheFlower())


                ),


                parallel(
                        autoCommands.WallIntaking,
                        follow(follower,OuttheFlower())


                ),
                parallel(
                        follow(follower, AlignToShootPart3()),
                        autoCommands.FlowerUp
                ),

                parallel(
                        autoCommands.Pollen_Shooting_Routine(),
                        autoCommands.OpenGate
                ),

                autoCommands.Shoot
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

        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        hwMap.Map(hardwareMap);

        autoCommands = new AutoCommands(follower, hwMap);
    }


    @Override
    public void start() {
        schedule(autoRoutine());
        Scheduler.schedule(autoCommands.TurretTrackingRoutine());
    }


    @Override
    public void loop() {
        hwMap.Map(hardwareMap);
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
    }




    @Override
    public void stop() {
        OpModeStorage.autonomousEndPose = follower.pose(); // Saves your position in that file
    }



    }
