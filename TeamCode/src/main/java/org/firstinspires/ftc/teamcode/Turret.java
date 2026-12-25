package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.BaseOpMode;
@Config
public class Turret {
    protected DcMotorEx launchMotor1;
    protected DcMotorEx launchMotor2;
    protected Servo turretServo;
    protected double TURRET_MAX_SPEED_DEG_PER_SEC;
    protected Servo turretServo2;
    protected AnalogInput servoEncoder;
    public static double SERVO_POSITION_FORWARD = 0.4185;
    public static double SERVO_POSITION_BACKWARD = 1;
    private double TURRET_LEFT_VOLTAGE = 3.03;
    private double TURRET_RIGHT_VOLTAGE = 0.242;
    public double LEFT_END_DEGREES = -135;
    public double RIGHT_END_DEGREES = 180;

    public static double targetVel1;
    public static double targetVel2;
    public double TURRET_LEFT_END = 0.0;
    public double TURRET_RIGHT_END = 1.0;
    protected boolean turretAutoAim = true;
    private double turretCommandedDeg = 180;
    private double turretTargetDeg = 180;
    private boolean turretAtLimit = false;
    private final ElapsedTime turretTimer = new ElapsedTime();
    public static double KD_1 = 0;
    public static double KD_2 = 0;
    public static double KF_1 = 13.1;
    public static double KF_2 = 13.6;
    public static double KI_1 = 0;
    public static double KI_2 = 0;
    public static double KP_1 = 128;
    public static double KP_2 = 150;

    public static double VELOCITY_1 = 825;
    public static double VELOCITY_2 = 1225;







    public Turret(HardwareMap hardwareMap){
        servoEncoder = hardwareMap.get(AnalogInput.class, "servo2");
        launchMotor1 = hardwareMap.get(DcMotorEx.class, "launch1");
        launchMotor2 = hardwareMap.get(DcMotorEx.class, "launch2");
        turretServo = hardwareMap.get(Servo.class, "turretServo");
        turretServo2 = hardwareMap.get(Servo.class, "turretServo2");
        launchMotor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launchMotor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launchMotor1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(KP_1, KI_1, KD_1, KF_1));
        launchMotor2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(KP_2, KI_2, KD_2, KF_2));
        launchMotor1.setMotorEnable();
        launchMotor2.setMotorEnable();

        launchMotor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launchMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launchMotor1.setDirection(DcMotorSimple.Direction.REVERSE);
        launchMotor2.setDirection(DcMotorSimple.Direction.FORWARD);
    }
//    public void updateTurret(double poseX, double poseY, double headingRad) {
//        double dt = turretTimer.seconds();
//        turretTimer.reset();
//        if (dt <= 0 || dt > 0.25) dt = 0.02; //first loop or a lag spike
//
//        //if auto aim is off or we cant aim, just hold where we are
////        turretTargetDeg = turretCommandedDeg;
////        if (turretAutoAim) {
////            double rough = getRoughAim(poseX, poseY, headingRad);
////            if (!Double.isNaN(rough)) turretTargetDeg = rough;
////        }
//
//        //move toward the target but not faster than the max speed
//        double maxStep = TURRET_MAX_SPEED_DEG_PER_SEC * dt;
//        double diff = turretTargetDeg - turretCommandedDeg;
//        if (Math.abs(diff) <= maxStep) {
//            turretCommandedDeg = turretTargetDeg;
//        } else {
//            turretCommandedDeg += Math.signum(diff) * maxStep;
//        }
//        servoPosition(Math.max(0, Math.min(1, angleToServoPos(turretCommandedDeg))));
//    }

    public void updateTurret(double poseX, double poseY, double headingRad, Double limelightTx, double goalX, double goalY) {
        double dt = turretTimer.seconds();
        turretTimer.reset();
        if (dt <= 0 || dt > 0.25) dt = 0.02; // Guard against lag spikes

        if (turretAutoAim) {
            if (limelightTx != null) {
                // Precision Vision Aiming: Use Limelight horizontal offset (tx)
                double currentAngle = servoPosToAngle(turretCommandedDeg);
                turretTargetDeg = currentAngle - limelightTx;
            } else {
                // Odometry Backup Aiming: Calculate field-relative angle to goal
                double goalAngle = Math.toDegrees(Math.atan2(goalY - poseY, goalX - poseX));
                double robotDeg = Math.toDegrees(headingRad);
                double relative = goalAngle - robotDeg;

                // Normalize relative angle to [-180, 180]
                while (relative > 180) relative -= 360;
                while (relative <= -180) relative += 360;

                turretTargetDeg = relative + 180; // Adjust depending on your turret's zero reference
            }
        }

        // Smooth movement toward target angle
        double targetServoPos = angleToServoPos(turretTargetDeg);
        servoPosition(Math.max(0.0, Math.min(1.0, targetServoPos)));
    }
    public double angleToServoPos(double angle) {
        if (angle > 225) {
            angle -= 360;
        }
        double progress = (angle + 135)/(315);
        return Math.max(Math.min(TURRET_RIGHT_END,progress*(TURRET_RIGHT_END-TURRET_LEFT_END) + TURRET_LEFT_END), TURRET_LEFT_END);
    }
    public double servoPosToAngle(double servoPos){
        double rawAngle = -135 + 315 * (servoPos -TURRET_LEFT_END)/(TURRET_RIGHT_END-TURRET_LEFT_END);
        if (rawAngle < 0 ) {
            rawAngle += 360;
        }
        return rawAngle;
    }
    public void turnAbsolute(double robotHeading, double targetHeading) { //takes [0,360], [0,360]
        double turretRelative = targetHeading - robotHeading;
        if (turretRelative < 0) {
            turretRelative += 360;
        }
        turnRelative(turretRelative);
    }
    public void turnRelative(double targetHeading) {
        //starts the turret and center degree
        //turretCommandedDeg = servoPosToAngle(turretServo.getPosition());
        servoPosition(angleToServoPos(targetHeading));
//        turretTargetDeg = targetHeading;
//        turretTimer.reset(); //for time
    }
    public void servoPosition(double position) {
//        turretServo.setPosition(position);
//        turretServo2.setPosition(position);
    }
    private double lastKP = Double.NaN, lastKI = Double.NaN, lastKD = Double.NaN, lastKF = Double.NaN;

    private double lastKP1 = Double.NaN;
    private double lastKI1 = Double.NaN;
    private double lastKD1 = Double.NaN;
    private double lastKF1 = Double.NaN;

    private double lastKP2 = Double.NaN;
    private double lastKI2 = Double.NaN;
    private double lastKD2 = Double.NaN;
    private double lastKF2 = Double.NaN;

    public void updateLauncherPidf() {

        // Launcher 1
        if (KP_1 != lastKP1 || KI_1 != lastKI1 ||
                KD_1 != lastKD1 || KF_1 != lastKF1) {

            PIDFCoefficients pidf1 =
                    new PIDFCoefficients(KP_1, KI_1, KD_1, KF_1);

            launchMotor1.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER, pidf1);

            lastKP1 = KP_1;
            lastKI1 = KI_1;
            lastKD1 = KD_1;
            lastKF1 = KF_1;
        }

        // Launcher 2
        if (KP_2 != lastKP2 || KI_2 != lastKI2 ||
                KD_2 != lastKD2 || KF_2 != lastKF2) {

            PIDFCoefficients pidf2 =
                    new PIDFCoefficients(KP_2, KI_2, KD_2, KF_2);

            launchMotor2.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER, pidf2);

            lastKP2 = KP_2;
            lastKI2 = KI_2;
            lastKD2 = KD_2;
            lastKF2 = KF_2;
        }
    }

    public double avgSpeed() {
        return (launchMotor2.getVelocity() + launchMotor1.getVelocity())/2.0;
    }
    public boolean isFast () {
        if (VELOCITY_1 <= 0 || VELOCITY_2 <= 0) return false;
        return launchMotor1.getVelocity() > 0.95 * targetVel1
                && launchMotor2.getVelocity() > 0.95 * targetVel2;
    }
    public void faceForward() {
        servoPosition(SERVO_POSITION_FORWARD);
    }
    public void faceBackward() {
        servoPosition(SERVO_POSITION_BACKWARD);
    }
    public void setVelocity(double velocity1, double velocity2) {
        launchMotor1.setVelocity(velocity1);
        launchMotor2.setVelocity(velocity2);
        targetVel1 = velocity1;
        targetVel2 = velocity2;
    }
    public double getAngle() {
        double position = (servoEncoder.getVoltage() - TURRET_LEFT_VOLTAGE)/(TURRET_RIGHT_VOLTAGE - TURRET_LEFT_VOLTAGE);
        return servoPosToAngle(position);
    }
    public double getVelocity(int id) {
        switch (id) {
            case 1:
                return launchMotor1.getVelocity();
            case 2:
                return launchMotor2.getVelocity();
            default:
                return -1;
        }
    }
}
