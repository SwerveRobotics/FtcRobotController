package org.firstinspires.ftc.teamcode;


import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

abstract public class BaseOpMode extends LinearOpMode {
    // Constants
    public static double MOTOR_D_VALUE = 1;
    public static double UPPER_LAUNCHER_SPEED_FAR = 2450;
    public static double LOWER_LAUNCHER_SPEED_FAR = 2000;

    public static double UPPER_LAUNCHER_SPEED_NEAR = 2300;
    public static double LOWER_LAUNCHER_SPEED_NEAR = 1900;

    public static double WHEEL_STOP_SPEED = 0;
    public static double TRANSFER_SPEED = 1200;
    public static double BALLS_TO_LAUNCH_TIME = 2000;
    public static double FOUR_BALLS_TIME = 10000;
//    public double [] GATE_VOLTS = {2.61,1.69}; //0.87,0.15
//    public double GATE_KP = 0.4;
    double AUTO_AIM_KP = 0.4;
//    public double gateError;
//    public static int gateIndex = 0;

//    double GATE_VOLT_TOLERANCE = 0.05;
    double GATE_CLOSE_POS = 0.6;
    double GATE_OPEN_POS = 0.25;

    double FLOWER_INTAKE_POS_UP = 0;
    double FLOWER_INTAKE_POS_DOWN = 0.49;
    double FLOWER_INTAKE_POS_WIGGLE = 0.41;

    // for auto aim (auto to teleop pose)
    public static double autoEndX = 84;
    public static double autoEndY = 90;
    public static double autoEndHeading = 270;

    // also for AUTOAIM
    double aimTargetX = 72;
    double aimTargetY = 72;

    public enum Alliance {
        RED,
        BLUE
    }

    // the near goal is the one closer to the audience (so it has a lower y value)
    public enum Goal {
        NEAR,
        FAR
    }

    public static Alliance chosenAlliance = Alliance.BLUE;
    public static Goal chosenGoal = Goal.NEAR;

    // coordinate options for aiming at
    public static double[] RED_FAR = {58, 86.5};
    public static double[] RED_NEAR = {58, 54.5};
    public static double[] BLUE_FAR = {84, 86.5};
    public static double[] BLUE_NEAR = {84, 54.5};



    // for launcher velocity
    public static double upperLauncherSpeed = UPPER_LAUNCHER_SPEED_NEAR;
    public static double lowerLauncherSpeed = LOWER_LAUNCHER_SPEED_NEAR;
    public double gatePos = GATE_CLOSE_POS;

    public static double PARTNER_LAUNCH_TIME= 7000;
    public static double DRIVING_CONTROL_DEADZONE = 0.05;

    protected DcMotorEx transferWheelMot;
    protected DcMotorEx lowerFlywheelMot;
    protected DcMotorEx upperFlywheelMot;
    protected DcMotorEx intakeMot;
    protected Servo leftFIServo; //flower intake
    protected Servo rightFIServo; //flower intake
    protected Servo gateServo;
//    protected AnalogInput gateServoFeedback;

    protected DcMotorEx FLMotor;
    protected DcMotorEx FRMotor;
    protected DcMotorEx BLMotor;
    protected DcMotorEx BRMotor;
    protected Limelight3A limelight;

    protected IMU imu;

    public void initializeHardware() {
        // Hardware map initialization
        upperFlywheelMot = hardwareMap.get(DcMotorEx.class, "motULauncher");
        lowerFlywheelMot = hardwareMap.get(DcMotorEx.class, "motLLauncher");
        transferWheelMot = hardwareMap.get(DcMotorEx.class, "feedLaunch");
        intakeMot = hardwareMap.get(DcMotorEx.class, "motIntake");

        leftFIServo = hardwareMap.get(Servo.class, "leftFIServo");
        rightFIServo = hardwareMap.get(Servo.class, "rightFIServo");

//        limelight = hardwareMap.get(Limelight3A.class, "limelight");
//        gateServoFeedback = hardwareMap.get(AnalogInput.class, "gateServoFeedback");
        gateServo = hardwareMap.get(Servo.class, "gateServo");



        FLMotor = hardwareMap.get(DcMotorEx.class, "FrontLeft");
        FRMotor = hardwareMap.get(DcMotorEx.class, "FrontRight");
        BLMotor = hardwareMap.get(DcMotorEx.class, "BackLeft");
        BRMotor = hardwareMap.get(DcMotorEx.class, "BackRight");

        imu = hardwareMap.get(IMU.class, "imu");

        // Set physical orientation of IMU -- TODO set these
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
        ));

        imu.initialize(parameters);


        // Initializing motor behaviors
        upperFlywheelMot.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        lowerFlywheelMot.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        intakeMot.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        transferWheelMot.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        FLMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        FRMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        BLMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        BRMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);



        upperFlywheelMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        lowerFlywheelMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transferWheelMot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMot.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        FLMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        FRMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BLMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BRMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        // Set PID coefficients for flywheel
        //upperFlywheelMot.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(300, 0, MOTOR_D_VALUE, 10));
        //lowerFlywheelMot.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(300, 0, MOTOR_D_VALUE, 10));

        // Set directions of motors
        upperFlywheelMot.setDirection(DcMotor.Direction.REVERSE);
        lowerFlywheelMot.setDirection(DcMotor.Direction.FORWARD);
        transferWheelMot.setDirection(DcMotor.Direction.FORWARD);
        intakeMot.setDirection(DcMotor.Direction.FORWARD);

        leftFIServo.setDirection(Servo.Direction.REVERSE);

        gateServo.setDirection(Servo.Direction.FORWARD);


    }

}
