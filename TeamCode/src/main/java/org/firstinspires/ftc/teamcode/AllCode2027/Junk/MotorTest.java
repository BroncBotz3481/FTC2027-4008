//package org.firstinspires.ftc.teamcode.AllCode2027.Junk;
//
//
//
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.Servo;
//
//@TeleOp
//public class MotorTest extends OpMode{
//
//    public Servo servo;
//    public Servo servo2;
//    public DcMotorEx motor;
//
//    @Override
//    public void init() {
//        servo = hardwareMap.get(Servo.class,"servo");
//        servo2 = hardwareMap.get(Servo.class,"servo2");
//        motor = hardwareMap.get(DcMotorEx.class, "motor");
//    }
//
//    @Override
//    public void loop() {
//        if (gamepad1.left_bumper) {
//            servo.setPosition(0.1);
//
//        }
//
//        if(gamepad1.right_bumper) {
//            servo2.setPosition(0.2);
//        }
//
//        if (gamepad1.dpad_down){
//            motor.setPower(0.5);
//
//        }
//
//        if (gamepad1.y) {
//            motor.setVelocity(1200);
//        }
//
//        if (gamepad1.x) {
//            motor.setVelocity(1100);
//        }
//    }
//}
