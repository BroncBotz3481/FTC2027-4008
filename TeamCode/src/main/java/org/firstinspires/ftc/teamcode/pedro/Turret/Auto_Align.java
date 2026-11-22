package org.firstinspires.ftc.teamcode.pedro.Turret;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.TeleOp.HwMap;
import org.firstinspires.ftc.teamcode.pedro.TuningStuff.Constants;

  public class Auto_Align {
    private Follower follower;
    private CRServo turretservo1, turretservo2;
    private DcMotorEx intakeMainLeft;

    public double TargetX = 56;
    public double TargetY = 50.75;

    public double getTheta() {
        double currentPositionX = follower.pose().x();

        double currentPositionY = follower.pose().y();

        follower.update();
        double absForwardPodValue = Math.abs(57 - currentPositionX);

        double absStrafePodValue = Math.abs(10 - currentPositionY);
        return Math.toDegrees(Math.atan2(absForwardPodValue, absStrafePodValue));
    }

    public enum currentState{
        red
    }


    public void init(){
       // intakeMainLeft = hardwareMap.get(DcMotorEx.class,"intakeMainLeft");
        intakeMainLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretservo1.setDirection(CRServo.Direction.FORWARD);
        turretservo2.setDirection(CRServo.Direction.FORWARD);
    }

//    @Override
//    public void loop(){
//
//        switch ();
//
//        turretservo1.setPower();
//    }




    }


