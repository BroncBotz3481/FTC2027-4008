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

    public double TargetVelocity = 1160;
    public double power;

    private Follower follower;
    HwMap hwMap = new HwMap();

    private ElapsedTime shooterTimer = new ElapsedTime();
    private ElapsedTime IntakingPhaseTimer = new ElapsedTime();

    // private ElapsedTime gatetimer = new ElapsedTime();

    private double kS = 0.066, kV = 0.0001715, kP = 0.005;
    double calculatedPower;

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



    private Command autoRoutine() {
        return sequential(
                OpenGate,
                FlowerUp,
                Pollen_Shooting_Routine(),
                Shoot,
                OpenGate,
                Simple_Intaking_Routine(),

                parallel(
                        Simple_Intaking_Routine(),
                        WallIntaking,

                        follow(follower, startToWallIntake())

                ),

                parallel(
                        Simple_Intaking_Routine(),
                        WallIntaking,
                        follow(follower, ComeBackToIntakeAgain())
                ),

                parallel(
                        WallIntaking,
                        follow(follower, IntakeWallPart2())
                ),

                follow(follower, GoingToShooterPt2()),


                CloseGate,

                parallel(
                        Pollen_Shooting_Routine(),
                        OpenGate
                ),

                Shoot,

                waitMs(500),
                follow(follower, AlignToFlower()),
                FlowerDown,

                parallel(
                        WallIntaking,
                        follow(follower,IntoTheFlower())


                ),


                parallel(
                        WallIntaking,
                        follow(follower,OuttheFlower())


                ),
                parallel(
                        follow(follower, AlignToShootPart3()),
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
        follower.setPose(start);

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


    public Command Pollen_Shooting_Routine() {
        return Command.build()

                .setStart(() -> {
                    shooterTimer.reset();
                })

                .setExecute(() -> {
                    hwMap.PollenShooterLeft.setPower(power);
                    hwMap.PollenShooterRight.setPower(power);
                })

                .setDone(() -> shooterTimer.milliseconds() >= 2000)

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

                .setDone(() -> IntakingPhaseTimer.milliseconds() >= 1250)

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

    Command WallIntaking = parallel(
            WallIntake()
    );


    @Override
    public void stop() {
        OpModeStorage.autonomousEndPose = follower.pose(); // Saves your position in that file
    }

    @Autonomous(name = "firstAutoWithTurret", group = "Autonomous")
    public static class firstAutoWithTurret extends OpMode {

        // ---------------------------------------------------------
        // SHOOTER
        // ---------------------------------------------------------

        public double TargetVelocity = 1160;
        public double power;

        private double kS = 0.066;
        private double kV = 0.0001715;
        private double kP = 0.005;

        double calculatedPower;

        private ElapsedTime shooterTimer = new ElapsedTime();
        private ElapsedTime IntakingPhaseTimer = new ElapsedTime();

        // ---------------------------------------------------------
        // HARDWARE AND PEDRO PATHING
        // ---------------------------------------------------------

        private Follower follower;
        HwMap hwMap = new HwMap();

        private final PoseFactory poseFactory = PoseFactory.degrees();

        // ---------------------------------------------------------
        // TURRET TRACKING
        // ---------------------------------------------------------

        // Red alliance
        private boolean isRedAlliance = true;

        private double hiveX = 0;
        private double hiveY = 0;

        private double kPTurret = 0.000253;
        private double tolerance = 100;

        private double calculatedAngle = 0;
        private double turnAngle = 0;

        private double targetTicks = 0;
        private double curPos = 0;
        private double errorTurret = 0;
        private double turretPower = 0;

        private final double ticksPerDegree = 16834 / 360.0;

        // ---------------------------------------------------------
        // RED ALLIANCE POSES
        // ---------------------------------------------------------

        private final Pose start = poseFactory.of(58-24, 8, 270);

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

        private final Pose ToFlower = poseFactory.of(46.5, 110, 90);

        private final Pose INTOTheFlower = poseFactory.of(46.5, 129, 90);

        private final Pose AlignToWallPostFlower = poseFactory.of(58.5, 132, 90);

        private final Pose park = poseFactory.of(11.928, 121.277, 90);
        private final Pose parkcontrol = poseFactory.of(61.3514, 108.7554, 0);

        // ---------------------------------------------------------
        // PATHS
        // ---------------------------------------------------------

        private Path startToWallIntake() {
            return Paths.curve(start, toLineOfBallsControlPoint, toLineOfBalls)
                    .constant(toLineOfBalls)
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.9));
        }

        private Path ComeBackToIntakeAgain() {
            return line(toLineOfBalls, BackItUp_LineofBalls)
                    .constant(BackItUp_LineofBalls);
        }

        private Path IntakeWallPart2() {
            return line(BackItUp_LineofBalls, IntakeBallsAgain)
                    .constant(IntakeBallsAgain);
        }

        public Path GoingToShooterPt2() {
            return Paths.curve(
                    IntakeBallsAgain,
                    point1Control1,
                    point1Control2,
                    point1Control3,
                    point1Control4,
                    GoToOtherSide
            ).linear(start, GoToOtherSide);
        }

        public Path AlignToFlower() {
            return line(GoToOtherSide, ToFlower)
                    .constant(ToFlower);
        }

        public Path IntoTheFlower() {
            return line(ToFlower, INTOTheFlower)
                    .constant(INTOTheFlower)
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.65));
        }

        public Path OuttheFlower() {
            return line(INTOTheFlower, ToFlower)
                    .constant(ToFlower);
        }

        public Path AlignToShootPart3() {
            return line(ToFlower, AlignToWallPostFlower)
                    .constant(AlignToWallPostFlower);
        }

        public Path park() {
            return Paths.curve(AlignToWallPostFlower, parkcontrol, park)
                    .constant(park);
        }

        // ---------------------------------------------------------
        // TURRET TRACKING COMMAND
        // ---------------------------------------------------------

        public Command TurretTrackingRoutine() {

            return Command.build()

                    .setExecute(() -> {

                        // Get current robot position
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

        // ---------------------------------------------------------
        // AUTONOMOUS ROUTINE
        // ---------------------------------------------------------

        private Command autoRoutine() {

            return sequential(

                    OpenGate,
                    FlowerUp,

                    Pollen_Shooting_Routine(),

                    Shoot,

                    Simple_Intaking_Routine(),

                    parallel(
                            Simple_Intaking_Routine(),
                            WallIntaking,
                            follow(follower, startToWallIntake())
                    ),

                    parallel(
                            Simple_Intaking_Routine(),
                            WallIntaking,
                            follow(follower, ComeBackToIntakeAgain())
                    ),

                    parallel(
                            WallIntaking,
                            follow(follower, IntakeWallPart2())
                    ),

                    follow(follower, GoingToShooterPt2()),

                    CloseGate,

                    parallel(
                            Pollen_Shooting_Routine(),
                            OpenGate
                    ),

                    Shoot,

                    waitMs(500),

                    follow(follower, AlignToFlower()),

                    FlowerDown,

                    parallel(
                            WallIntaking,
                            follow(follower, IntoTheFlower())
                    ),

                    parallel(
                            WallIntaking,
                            follow(follower, OuttheFlower())
                    ),

                    parallel(
                            follow(follower, AlignToShootPart3()),
                            FlowerUp
                    ),

                    parallel(
                            Pollen_Shooting_Routine(),
                            OpenGate
                    ),

                    Shoot
            );
        }

        // ---------------------------------------------------------
        // INITIALIZATION
        // ---------------------------------------------------------

        @Override
        public void init() {

            Scheduler.reset();

            follower = Constants.create(hardwareMap);

            follower.setPose(start);

            hwMap.Map(hardwareMap);

            hwMap.intakeMain2.setMode(
                    DcMotorEx.RunMode.STOP_AND_RESET_ENCODER
            );

            hwMap.intakeMain2.setMode(
                    DcMotorEx.RunMode.RUN_WITHOUT_ENCODER
            );

            OpModeStorage.turretZeroTicks = 0;
            OpModeStorage.turretZeroedInAuto = true;
        }

        // ---------------------------------------------------------
        // START
        // ---------------------------------------------------------

        @Override
        public void start() {

            // Start the original autonomous
            schedule(autoRoutine());

            // Start turret tracking independently
            schedule(TurretTrackingRoutine());
        }

        // ---------------------------------------------------------
        // MAIN LOOP
        // ---------------------------------------------------------

        @Override
        public void loop() {

            // Shooter velocity control
            double currentVelocity =
                    hwMap.PollenShooterRight.getVelocity();

            double error = TargetVelocity - currentVelocity;

            double ff = (kV * TargetVelocity) + kS;

            double fb = error * kP;

            power = fb + ff;

            // Update Pedro Pathing
            follower.update();

            // Execute all Ivy commands
            Scheduler.execute();

            // Telemetry
            telemetry.addData("X", follower.pose().x());
            telemetry.addData("Y", follower.pose().y());

            telemetry.addData(
                    "Heading",
                    Math.toDegrees(follower.pose().heading())
            );

            telemetry.addData("Follower Mode", follower.mode());

            telemetry.addData("Shooter Velocity", currentVelocity);

            // Turret telemetry
            telemetry.addLine("------ TURRET TRACKING ------");

            telemetry.addData("Hive X", hiveX);
            telemetry.addData("Hive Y", hiveY);

            telemetry.addData("Calculated Angle", calculatedAngle);
            telemetry.addData("Turret Angle", turnAngle);

            telemetry.addData("Target Ticks", targetTicks);
            telemetry.addData("Current Encoder", curPos);

            telemetry.addData("Turret Error", errorTurret);
            telemetry.addData("Turret Power", turretPower);

            telemetry.update();
        }

        // ---------------------------------------------------------
        // SHOOTER COMMAND
        // ---------------------------------------------------------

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
                            hwMap.PollenShooterRight,
                            hwMap.gatePollen
                    );
        }

        // ---------------------------------------------------------
        // SIMPLE INTAKE COMMAND
        // ---------------------------------------------------------

        Command Simple_Intaking_Routine() {

            return Command.build()

                    .setStart(() -> {
                        IntakingPhaseTimer.reset();
                    })

                    .setExecute(() -> {

                        hwMap.intakeMain1.setPower(hwMap.intakePower);
                        hwMap.intakeMain2.setPower(hwMap.intakePower);

                    })

                    .setDone(() ->
                            IntakingPhaseTimer.milliseconds() >= 1250
                    )

                    .setEnd(endCondition -> {

                        hwMap.intakeMain1.setPower(0);
                        hwMap.intakeMain2.setPower(0);

                    });
        }

        // ---------------------------------------------------------
        // WALL INTAKE COMMAND
        // ---------------------------------------------------------

        Command WallIntake() {

            return Command.build()

                    .setStart(() -> {

                        IntakingPhaseTimer.reset();

                        hwMap.gatePollen.setPosition(
                                hwMap.gatePollenClosePos
                        );

                    })

                    .setExecute(() -> {

                        hwMap.intakeMain1.setPower(hwMap.intakePower);
                        hwMap.intakeMain2.setPower(hwMap.intakePower);

                    })

                    .setDone(() ->
                            IntakingPhaseTimer.milliseconds() >= 1500
                    )

                    .setEnd(endCondition -> {

                        hwMap.intakeMain1.setPower(0);
                        hwMap.intakeMain2.setPower(0);

                    });
        }

        // ---------------------------------------------------------
        // MECHANISM COMMANDS
        // ---------------------------------------------------------

        Command OpenGate = instant(
                () -> hwMap.gatePollen.setPosition(
                        hwMap.gatePollenOpenPos
                )
        );

        Command CloseGate = instant(
                () -> hwMap.gatePollen.setPosition(
                        hwMap.gatePollenClosePos
                )
        );

        Command FlowerUp = instant(
                () -> hwMap.flowerIntake.setPosition(
                        hwMap.flowerIntakeBasePos
                )
        );

        Command FlowerDown = instant(
                () -> hwMap.flowerIntake.setPosition(
                        hwMap.flowerIntakeIntakingPos
                )
        );

        Command Shoot = parallel(
                OpenGate,
                Pollen_Shooting_Routine(),
                Simple_Intaking_Routine()
        );

        Command WallIntaking = parallel(
                WallIntake()
        );

        // ---------------------------------------------------------
        // STOP
        // ---------------------------------------------------------

        @Override
        public void stop() {

            OpModeStorage.autonomousEndPose = follower.pose();

            hwMap.turretservo1.setPower(0);
            hwMap.turretservo2.setPower(0);

            hwMap.PollenShooterLeft.setPower(0);
            hwMap.PollenShooterRight.setPower(0);

            hwMap.intakeMain1.setPower(0);
            hwMap.intakeMain2.setPower(0);

        }
    }
}