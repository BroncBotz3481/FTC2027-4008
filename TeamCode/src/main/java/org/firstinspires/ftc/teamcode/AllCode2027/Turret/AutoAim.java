package org.firstinspires.ftc.teamcode.AllCode2027.Turret;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import static com.pedropathing.ivy.Scheduler.schedule;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.AllCode2027.TuningStuff.Constants;

public class AutoAim extends OpMode {
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();

    private final Pose startPose = p.of(24, 24, -90);
    @Override
    public void init(){
        follower = Constants.create(hardwareMap);

        follower.setPose(startPose);



    }

    @Override
    public void loop(){


        double HiveX = 57;
        double HiveY = 51;

        Pose robotpose = follower.pose();
        double CurrentX = robotpose.x();
        double CurrentY = robotpose.y();
        double heading = Math.toDegrees(robotpose.heading());

        double dy = HiveY - CurrentY;
        double dx = HiveX - CurrentX;

        double Angle = Math.toDegrees(Math.atan2(dy,dx));


        double CalculatedAngle = AngleUnit.normalizeDegrees(Angle-heading);
        double TurretAngle = AngleUnit.DEGREES.normalize(CalculatedAngle - heading);



        double TicksToDegrees = 8192.00/360.00;

        double CalculatedTicks = TicksToDegrees * TurretAngle;


        follower.update();
        telemetry.addData("Robot X", robotpose.x());
        telemetry.addData("Robot Y", robotpose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotpose.heading()));
        telemetry.addData("TurretAngle", TurretAngle);
        telemetry.addData("CalculatedAngle", CalculatedAngle);
        telemetry.addData("Calculated Ticks", CalculatedTicks);

    }
}
