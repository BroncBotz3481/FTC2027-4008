//package org.firstinspires.ftc.teamcode.pedro.Autos;
//
//import com.pedropathing.api.Paths;
//
//import com.pedropathing.api.PoseFactory;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.math.Pose;
//import com.pedropathing.paths.Path;
//import com.pedropathing.ivy.Command;
//import com.pedropathing.ivy.Scheduler;
//import static com.pedropathing.ivy.Scheduler.schedule;
//import static com.pedropathing.ivy.groups.Groups.parallel;
//import static com.pedropathing.ivy.groups.Groups.sequential;
//import static com.pedropathing.ivy.pedro.PedroCommands.follow;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.Disabled;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//
//import org.firstinspires.ftc.teamcode.pedro.TeleOp.HwMap;
//import org.firstinspires.ftc.teamcode.pedro.TuningStuff.Constants;
//
//@Autonomous(name = "Red", group = "Autonomous")
//@Disabled
//public class AutoRed extends LinearOpMode {
//
//
//    private AutoCommands AutoCommands;
//    private Follower follower;
//    HwMap hwMap = new HwMap();
//
//    private final PoseFactory poseFactory = PoseFactory.degrees();
//
//    private final Pose startPose = poseFactory.of(54.44, 131.74, 90);
//    private final Pose endPose = poseFactory.of(9.94, 110.8, 90);
//
//    // Autonomous routine
//    public Command autoRoutine() {
//        return sequential(
//                AutoCommands.Close_Gate,
//                AutoCommands.Chill,
//                AutoCommands.Pollen_Shooting_Routine(),
//                parallel(
//                        AutoCommands.Simple_Intaking_Routine()
//                ),
//                follow(follower, parkPath())
//        );    }
//
//    @Override
//    public void runOpMode() {
//        hwMap.Map(hardwareMap);
//        Scheduler.reset();
//        follower = Constants.create(hardwareMap);
//        follower.setPose(startPose);
//        follower.update();
//
//        waitForStart();
//        schedule(autoRoutine());
//
//        while (opModeIsActive()) {
//            follower.update();
//            Scheduler.execute();
//
//            telemetry.addData("x", follower.pose().x());
//            telemetry.addData("y", follower.pose().y());
//            telemetry.addData("heading", follower.pose().heading());
//
//            if (follower.currentPath() != null) {
//                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
//                telemetry.addData("Path number", follower.pathIndex());
//            }
//
//            telemetry.update();
//        }
//    }
//
//    public Path parkPath() {
//        return Paths.line(startPose, endPose).constant(endPose);
//    }
//
//
//
//}