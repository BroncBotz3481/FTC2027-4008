package org.firstinspires.ftc.teamcode.FlywheelTuning;

import com.pedropathing.controllers.Controller;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


@TeleOp
public class Pedro_Flywheel extends OpMode {

    @Override
    public void init(){
        Controller flywheelP = Controller.proportional(0.005);
        Controller flywheelkV = Controller.proportionalFeedforward(0.000202);
        Controller flywheelkS = Controller.staticFeedforward(0.15);

        Controller Final = Controller.sum(flywheelP,flywheelkS,flywheelkV);
    }

    @Override
    public void loop(){







    }



}
