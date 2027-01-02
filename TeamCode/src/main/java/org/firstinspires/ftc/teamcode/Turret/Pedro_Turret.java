package org.firstinspires.ftc.teamcode.Turret;

import com.pedropathing.controllers.Controller;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;

import static org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.normalizeDegrees;


@TeleOp
public class Pedro_Turret extends OpMode {

    @Override
    public void init(){
        Controller turretPid = Controller.pid(0.00175,0.0,0.0);
    }

    @Override
    public void loop(){

    }



}
