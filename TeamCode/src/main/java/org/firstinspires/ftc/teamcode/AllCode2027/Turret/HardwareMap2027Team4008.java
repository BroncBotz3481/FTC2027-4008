package org.firstinspires.ftc.teamcode.AllCode2027.Turret;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class HardwareMap2027Team4008 {

    public DcMotorEx PollenShooter,intakeMain2 = null;
    public DcMotor intakeMain1 = null;
    public Servo flowerIntake, gatePollen, HoodPollen = null;

    // Turret (continuous servo + REV through bore encoder in a motor port)
    public CRServo turretServo = null;
    public DcMotorEx turretEncoder = null;

    // Odometry
    public GoBildaPinpointDriver pinpoint = null;

    public VoltageSensor batteryvoltageSensor = null;
    public DcMotor DriveLeftFront = null;
    public DcMotor DriveRightFront = null;
    public DcMotor DriveLeftBack = null;
    public DcMotor DriveRightBack = null;


    //Constants


    //gate
    private double gatePollenClosePos = 0;
    private double gatePollenOpenPos = 0;

    //FlowerIntake
    private double flowerIntakeBlockingPos = 0;
    private double flowerIntakeIntakingPos = 0;
    private double flowerIntakeBasePos = 0;

    //Hood
    private double PollenHoodDefaultPose = 0.5;
    private double PollenHoodCalculatedPose = 0;


    com.qualcomm.robotcore.hardware.HardwareMap hwMap = null;


    public void Map(com.qualcomm.robotcore.hardware.HardwareMap hardwareMap) {
        hwMap = hardwareMap;

        intakeMain1 = hwMap.get(DcMotor.class, "intakeMain1");
        intakeMain2 = hwMap.get(DcMotorEx.class,"intakeMain2");
        PollenShooter = hwMap.get(DcMotorEx.class, "outtake2");
        //Done
        gatePollen = hwMap.get(Servo.class, "gatePollen");
        flowerIntake = hwMap.get(Servo.class,"flowerIntake");
        HoodPollen = hwMap.get(Servo.class,"HoodPollen");

        turretServo = hwMap.get(CRServo.class, "turretServo");
       // turretEncoder = hwMap.get(DcMotorEx.class, "turretEncoder");

        pinpoint = hwMap.get(GoBildaPinpointDriver.class, "pinpoint");

        // android.hardware.Sensor doesn't work for this, VoltageSensor does
        batteryvoltageSensor = hwMap.voltageSensor.iterator().next();

        DriveLeftFront = hwMap.get(DcMotor.class, "leftFront");
        DriveRightFront = hwMap.get(DcMotor.class, "rightFront");
        DriveLeftBack = hwMap.get(DcMotor.class, "leftBack");
        DriveRightBack = hwMap.get(DcMotor.class, "rightBack");


        //   Lights = hwMap.get(RevBlinkinLedDriver.class,"Lights");
        intakeMain1.setDirection(DcMotor.Direction.FORWARD);
        intakeMain1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intakeMain1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMain1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intakeMain2.setDirection(DcMotor.Direction.FORWARD);
        intakeMain2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intakeMain2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMain2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        PollenShooter.setDirection(DcMotor.Direction.FORWARD);
        PollenShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        PollenShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        PollenShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
       // PollenShooter.setVelocityPIDFCoefficients(0,0,0,0);

        // turret
        turretServo.setDirection(CRServo.Direction.FORWARD);
        turretEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // pinpoint
        pinpoint.setOffsets(0, 0, DistanceUnit.MM); //TODO: pod offsets
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();

        // drive (left side reversed so mecanum drive goes the right way)
        DriveLeftBack.setDirection(DcMotor.Direction.REVERSE);
        DriveLeftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        DriveLeftBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        DriveLeftBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        DriveRightBack.setDirection(DcMotor.Direction.FORWARD);
        DriveRightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        DriveRightBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        DriveRightBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        DriveRightFront.setDirection(DcMotor.Direction.FORWARD);
        DriveRightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        DriveRightFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        DriveRightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        DriveLeftFront.setDirection(DcMotor.Direction.REVERSE);
        DriveLeftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        DriveLeftFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        DriveLeftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

    }
}