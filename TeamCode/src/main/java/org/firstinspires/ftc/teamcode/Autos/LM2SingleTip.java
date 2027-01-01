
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
import static com.pedropathing.ivy.Scheduler.schedule;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.TeleOp.OpModeStorage;
import org.firstinspires.ftc.teamcode.TeleOp.HwMap;
import org.firstinspires.ftc.teamcode.TuningStuff.Constants;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
@Disabled
@Autonomous(name = "LM2SingleTip", group = "LM2")
public class LM2SingleTip extends OpMode {

    // =====================================================
    // SHOOTER CONSTANTS
    // =====================================================

    public double TargetVelocity = 1160;
    public double power;

    private double kS = 0.066;
    private double kV = 0.0001715;
    private double kP = 0.005;

    private ElapsedTime shooterTimer = new ElapsedTime();

    private ElapsedTime IntakingPhaseTimer = new ElapsedTime();
    // =====================================================
    // PEDRO PATHING
    // =====================================================

    private Follower follower;
    private HwMap hwMap = new HwMap();

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Starting position
    private final Pose start = poseFactory.of(58.5, 132, 90);

    // Parking position
    private final Pose park = poseFactory.of(11.928, 121.277, 90);

    // Parking control point
    private final Pose parkcontrol = poseFactory.of(61.3514, 108.7554, 0);


    // =====================================================
    // PARKING PATH
    // =====================================================

    private Path parkPath() {

        return Paths.curve(start, parkcontrol, park)
                .constant(park);
    }


    // =====================================================
    // AUTONOMOUS ROUTINE
    // =====================================================

    private Command autoRoutine() {

        return sequential(

                // Wait 10 seconds at starting position
                waitMs(5000),

                parallel(OpenGate,
                        FlowerUp),

                Pollen_Shooting_Routine(),
                Shoot,
                // Shoot while standing stillw
//            waitMs(1000),
                // Drive to parking position
                follow(follower, parkPath())

        );
    }


    // =====================================================
    // INITIALIZATION
    // =====================================================

    @Override
    public void init() {

        Scheduler.reset();

        follower = Constants.create(hardwareMap);

        follower.setPose(start);

        hwMap.Map(hardwareMap);

        // Initialize autonomous hardware
        hwMap.intakeMain2.setPower(0);

        telemetry.addLine("Wait Shoot Park Initialized");
        telemetry.addData("Start X", start.x());
        telemetry.addData("Start Y", start.y());
        telemetry.update();
    }


    // =====================================================
    // START
    // =====================================================

    @Override
    public void start() {

        schedule(autoRoutine());
    }


    // =====================================================
    // MAIN LOOP
    // =====================================================

    @Override
    public void loop() {

        follower.update();

        // Calculate shooter velocity control
        double currentVelocity =
                hwMap.PollenShooterRight.getVelocity();

        double error = TargetVelocity - currentVelocity;

        double ff = (kV * TargetVelocity) + kS;
        double fb = error * kP;

        power = ff + fb;

        // Execute autonomous commands
        Scheduler.execute();

        // Telemetry
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());

        telemetry.addData(
                "Heading",
                Math.toDegrees(follower.pose().heading())
        );

        telemetry.addData("Shooter Velocity", currentVelocity);
        telemetry.addData("Target Velocity", TargetVelocity);
        telemetry.addData("Shooter Power", power);
        telemetry.addData("Follower Mode", follower.mode());

        telemetry.update();
    }


    // =====================================================
    // SHOOTER ROUTINE
    // =====================================================

    public Command Pollen_Shooting_Routine() {

        return Command.build()

                .setStart(() -> {
                    shooterTimer.reset();
                })

                .setExecute(() -> {

                    hwMap.PollenShooterLeft.setPower(power);
                    hwMap.PollenShooterRight.setPower(power);

                })

                .setDone(() ->
                        shooterTimer.milliseconds() >= 2000
                )

                .setEnd(endCondition -> {

                    hwMap.PollenShooterLeft.setPower(0);
                    hwMap.PollenShooterRight.setPower(0);

                })

                .requiring(
                        hwMap.PollenShooterLeft,
                        hwMap.PollenShooterRight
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

                .setDone(() -> IntakingPhaseTimer.milliseconds() >= 3000)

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
    Command Shoot = parallel(
            OpenGate,
            Pollen_Shooting_Routine(),
            Simple_Intaking_Routine()

    );


    // =====================================================
    // STOP
    // =====================================================

    @Override
    public void stop() {

        hwMap.PollenShooterLeft.setPower(0);
        hwMap.PollenShooterRight.setPower(0);

        OpModeStorage.autonomousEndPose = follower.pose();
    }
}
