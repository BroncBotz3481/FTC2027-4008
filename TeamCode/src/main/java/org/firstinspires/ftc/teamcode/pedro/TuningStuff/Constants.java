package org.firstinspires.ftc.teamcode.pedro.TuningStuff;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.revhub.localizers.RevHubIMU;
import com.pedropathing.revhub.localizers.TwoWheelConfig;
import com.pedropathing.revhub.localizers.TwoWheelLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {



    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("fld");
        c.frontRightName.set("frd");
        c.backLeftName.set("bld");
        c.backRightName.set("brd");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        c.xPodOffset.set(3.1261720432071236);
        c.yPodOffset.set(-2.2866918909268117);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });



    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.44778575139110544);
                Controller secondaryTranslationalForward = Controller.proportional(0.1654448700833727);
                Controller primaryTranslationalLateral = Controller.proportional(0.9587882338147382);
                Controller secondaryTranslationalLateral = Controller.proportional(0.354246633101101);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.015652017748838547));
                c.brake.set(Controller.proportionalFeedforward(0.013304215086512765));

                c.headingFeedback.set(Controller.proportional(6.447121939601156));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0650302227578282, 0.003198768013436015));

                c.linearBrakeCoefficients.set(Matrix.diag(0.0923776438339863, 0.1075212401710547));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0013458057416421935, 5.790655148732541E-4));

                c.maxAchievableForwardVelocity.set(71.61079102606246);
                c.maxAchievableStrafeVelocity.set(53.6090626709957);
                c.naturalForwardDeceleration.set(51.68809721877337);
                c.naturalStrafeDeceleration.set(76.69604706661924);

//                c.maxVelocityConstraint.set(60.0);
//                c.maxAccelerationConstraint.set(60.0);
            }
    );





    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

}



//    public static PinpointConfig localizerConfig = new PinpointConfig(
//            c -> {
//                c.name.set("pinpoint");
//                c.xPodOffset.set(2.187);
//                c.yPodOffset.set(-4.572);
//                c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
//                c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
//            }
//    )















// Lots fo jitter pid values
/*public static ForesightConfig foresightConfig = new ForesightConfig(
        c -> {
            Controller primaryTranslationalForward = Controller.proportional(0.2786636044990358);
            Controller secondaryTranslationalForward = Controller.proportional(0.10295875583374607);
            Controller primaryTranslationalLateral = Controller.proportional(0.14769491547094044);
            Controller secondaryTranslationalLateral = Controller.proportional(0.054569324785687726);

            c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

            c.coast.set(Controller.proportionalFeedforward(0.011350664217091716));
            c.brake.set(Controller.proportionalFeedforward(0.009648064584527959));

            c.headingFeedback.set(Controller.proportional(5.866511963473896));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06930897539832256, 0.0038751215057113604));

            c.linearBrakeCoefficients.set(Matrix.diag(0.08944490728182519, 0.051387149323076343));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.0012028031124618115, 6.962023396299491E-4));

            c.maxAchievableForwardVelocity.set(83.5481133846109);
            c.maxAchievableStrafeVelocity.set(136.7493332448745);
            c.naturalForwardDeceleration.set(33.03205887234673);
            c.naturalStrafeDeceleration.set(129.5355317684777);
        }
);*/

