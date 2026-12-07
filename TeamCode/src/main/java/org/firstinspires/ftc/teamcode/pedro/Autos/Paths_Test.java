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
//
//import static com.pedropathing.api.Paths.line;
//import static com.pedropathing.ivy.Scheduler.schedule;
//import static com.pedropathing.ivy.groups.Groups.parallel;
//import static com.pedropathing.ivy.groups.Groups.sequential;
//import static com.pedropathing.ivy.pedro.PedroCommands.follow;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.Disabled;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//
//import org.firstinspires.ftc.teamcode.pedro.TeleOp.HwMap;
//import org.firstinspires.ftc.teamcode.pedro.TuningStuff.Constants;
//
//@Autonomous(name = "AutoPath", group = "Autonomous")
//public class Paths_Test extends OpMode {
//
//
//    private AutoCommands AutoCommands;
//    private Follower follower;
//    HwMap hwMap = new HwMap();
//
//    private final PoseFactory poseFactory = PoseFactory.degrees();
////redalliance poses
//    private final Pose start = poseFactory.of(58, 8, 180);
//    private final Pose corner = poseFactory.of(11, 8, 180);
//    private final Pose point2 = poseFactory.of(23, 8, 180);
//    private final Pose point3 = poseFactory.of(10, 8, 180);
//    private final Pose point4Start = poseFactory.of(10, 8, 180);
//    private final Pose point4 = poseFactory.of(43, 115, 90);
//    private final Pose point5 = poseFactory.of(47, 120, 90);
//    private final Pose point6 = poseFactory.of(8.5, 115, 90);
//
//
//    public Path path1() {
//        return Paths.line(start, corner).constant(corner);
//    }
//
//    public Path path2() {
//        return Paths.line(corner, point2).constant(point2);
//    }
//
//    public Path path3() {
//        return Paths.line(point2, point3).constant(point3);
//    }
//
//
//    private Path startToScore() {
//        return line(start, corner).linear(start, corner);
//    }
//    private Path Back(){
//        return line(corner, point2).linear(corner, point2);
//    }
//    private Path Intake2(){
//        return line(point2, point3).linear(point2, point3);
//    }
//
//    public Path ToFlower() {
//        return Paths.line(point4Start, point4).linear(point4Start, point4);
//    }
//
//    public Path StickItIn() {
//        return Paths.line(point4, point5).constant(point5);
//    }
//
//    public Path Park() {
//        return Paths.line(point5, point6).constant(point6);
//    }
//
//    private Command autoRoutine() {
//        return sequential(
//                follow(follower, startToScore()),
//                follow(follower, Back()),
//                follow(follower,Intake2()),
//                follow(follower,ToFlower()),
//                follow(follower,StickItIn()),
//                follow(follower,Park())
//        );
//    }
//
//    @Override
//    public void init() {
//        Scheduler.reset();
//        follower = Constants.create(hardwareMap);
//        follower.setPose(start);
//        follower.update();
//
//    }
//
//    @Override
//    public void start() {
//        schedule(autoRoutine());
//    }
//
//
//    @Override
//    public void loop() {
//
//
//        follower.update();
//        Scheduler.execute();
//        // add your other methods needed in the loop here
//        telemetry.addData("X", follower.pose().x());
//        telemetry.addData("Y", follower.pose().y());
//        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
//        telemetry.addData("Follower Mode", follower.mode());
//        telemetry.update();
//    }
//}
//
