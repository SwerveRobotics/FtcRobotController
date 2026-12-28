package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
//import com.google.blocks.ftcrobotcontroller.runtime.HardwareAccess;
//import com.google.blocks.ftcrobotcontroller.runtime.Limelight3AAccess;
import com.loonybot.sidekick.Sidekick;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import java.util.List;
import java.util.Set;


@Config
abstract public class BaseOpMode extends LinearOpMode {
//    public double getRoughAim(double poseX, double poseY, List<Integer> allianceTags);

    public enum Alliance {
        RED,
        BLUE
    }
    public enum SpeedMode {
        COMP,
        DEBUG,
        PID_TUNING
    }

    public enum UpCell {
        AUDIENCE,
        SCORING_TABLE,
        UNKNOWN
    }
    protected Sidekick sk = new Sidekick();
    protected SpeedMode speed;

    //motors;
    protected DcMotorEx launchMotor1;
    protected DcMotorEx launchMotor2;
    protected Servo turretServo;
    protected Servo turretServo2;
    protected DcMotorEx intakeMotor;
    protected DcMotorEx transferMotor;
    protected AnalogInput servoEncoder;
    public double BLUE_GOAL_X = 84;
    public double RED_GOAL_X = 58;
    public double GOAL_Y_HIGH = 88;
    public double GOAL_Y_LOW = 56;
    public double LAUNCH_ANGLE_HORIZON_DEGREES = 75;
    protected Servo gate;
    protected Servo flowerRamp;
    protected GoBildaPinpointDriver pinpoint;
    protected Limelight3A limelight;

    protected Alliance chosenAlliance = Alliance.RED;
    protected Follower follower;
    protected RevBlinkinLedDriver light;
//67

    protected UpCell upCell = UpCell.AUDIENCE; //which cell is up, step 1 sets this
    //to TEST turret servo in teleop
    public Turret turret;
    //constants
    public static double LAUNCH_TIME = 1000.0;
    public static double INTAKE_SPEED = 1.0;
    public static double sotmConstant = .45;

    public static double TRANSFER_INTAKE_SPEED = 0.5;

    public static double GATE_OPEN = 0;
    public static double GATE_CLOSED = 0.13;

    public static double TRANSFER_SPEED = 1.0;//1
    public static double CONSTANTTHINGY = 290;

    public static double RAMP_UP = 0.91;

    public static double RAMP_DOWN = 0.49;

    //autoaim TODO: tune these values

    protected double limelightAngle = 39.4;
    private static final double[] tagCMOffset = {-16.5, -7, 7, 16.5};
    // For seeing if hive is down or not
    public boolean hiveDown = true;

    public static boolean AUDIENCE_CELL_IS_HIGH_Y = true; //TODO which y is which cell

    public final List<Integer> RED_LIST = List.of(30, 31, 32, 33, 34, 35, 36, 37);
    public final List<Integer> BLUE_LIST = List.of(38, 39, 40, 41, 42, 43, 44, 45);
    protected int loops;
    protected int telemetryPeriod = 50;
    protected Position rotatePitch(Position p, double angleDegrees) {
        double angleRadians = Math.toRadians(angleDegrees);
        double x = p.x;
        double y = p.y*Math.cos(angleRadians) - p.z * Math.sin(angleRadians);
        double z = p.y*Math.sin(angleRadians) + p.z * Math.cos(angleRadians);
        return new Position(p.unit, x, y, z, 67);
    }
    protected Position rotateYaw(Position p, double angleDegrees) {
        double angleRadians = Math.toRadians(angleDegrees);
        double x = p.x * Math.cos(angleRadians) - p.y * Math.sin(angleRadians);
        double y = p.x * Math.sin(angleRadians) + p.y * Math.cos(angleRadians);
        double z = p.z;
        return new Position(p.unit, x, y, z, 67);
    }
    protected static Position allegedTagPosition(int id) {
        double x = 181;
        double y = 181;
        double z = 126;
        byte close;
        int offset = (id + 2) % 4;
        if (id < 34) { //red close to origin
            x += 32.375;
            y -= 32.375;
            close = 1;

        } else if (id < 38) { //red far
            x += 32.375;
            y += 32.375;
            close = -1;

        } else if (id < 42) { //blue far
            x -= 32.375;
            y += 32.375;
            close = -1;

        } else { //blue close
            x -= 32.375;
            y -= 32.375;
            close = 1;
        }
        x += close * tagCMOffset[offset];
        return new Position(DistanceUnit.CM, x, y, z, 67);
    }
    protected boolean tagHigh(Position p) {
        return p.y > 120;
    }
    protected Position cameraPositionField(LLResultTypes.FiducialResult tag) {
        Position cameraToTarget = rotateYaw(rotatePitch(tag.getTargetPoseCameraSpace().getPosition(), -limelightAngle), -getTurretAbsoluteAngle());
        Position fieldToTarget = allegedTagPosition(tag.getFiducialId());
        boolean tagHigh = tagHigh(cameraToTarget);
        telemetry.addData("Tag " + tag.getFiducialId() + " is up", tagHigh);
        return subtractPositions(fieldToTarget, cameraToTarget, DistanceUnit.CM);
    }
    protected Position subtractPositions(Position p1, Position p2, DistanceUnit unit) {
        p1 = p1.toUnit(unit);
        p2 = p2.toUnit(unit);
        double x = p1.x -p2.x;
        double y = p1.y -p2.y;
        double z = p1.y -p2.y;
        return new Position(unit, x, y, z, 67);
    }
    protected Position cameraPositionRobot() {
        double angleRad = Math.toRadians(turret.getAngle()+follower.pose().heading());
        double x = 14.5 * Math.cos(angleRad);
        double y = 14.5 * Math.sin(angleRad);
        double z = 29.6;
        return new Position(DistanceUnit.CM, x,y,z, 67);
    }
    protected Pose getRobotPose(LLResultTypes.FiducialResult tag) {
        Position robotPosition = subtractPositions(cameraPositionField(tag), cameraPositionRobot(), DistanceUnit.INCH);
        if (Math.abs(robotPosition.z) < 3) {
            return new Pose(robotPosition.x, robotPosition.y, follower.pose().heading());
        } else {
            telemetry.addLine("Robot Pose is off by 3 inches vertically or more");
            return follower.pose();
        }
    }
    protected double getTurretAbsoluteAngle() {
        return (turret.getAngle() + follower.pose().heading()) % 360.0;
    }
    protected Pose votePose(LLResult pic) {
        int count = 0;
        double xSum = 0;
        double ySum = 0;
        Pose currPose;
        for (LLResultTypes.FiducialResult tag : pic.getFiducialResults()) {
            currPose = getRobotPose(tag);
            xSum += currPose.x();
            ySum += currPose.y();
            count ++;
        }
        xSum /= count;
        ySum /= count;
        return new Pose(xSum, ySum, follower.pose().heading());
    }


    //---------------------------------------------------------------
    protected boolean IS_HIVE_SCORABLE() {
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            boolean foundScorableTarget = false;
            double targetErrorX = 0;
            for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                int id = tag.getFiducialId();
                double distMM = distanceToTag(tag);
                if (distMM > 0.85) { //dist of 800 or less is down, dist of 900 or more is up
                    if (tagBelongs(chosenAlliance, id)) {
                        foundScorableTarget = true;
                    } else {
                        telemetry.addLine("wrong team detected");
                    }
                }
                targetErrorX = tag.getTargetXDegrees();
                telemetry.addData("Horizontal Error (tx)", targetErrorX);
                telemetry.addData("Distance to camera", distanceToTag(tag));
            }
            if (!foundScorableTarget) {
                telemetry.addData("status", "Target Not Found");
                return false;
            }
            return foundScorableTarget;
        } else {
            telemetry.addData("status", "No Valid Targets Visible");
        }
        return false;
    }

    protected double distanceToTag(LLResultTypes.FiducialResult tag) {
        Position x = tag.getTargetPoseCameraSpace().getPosition();
        return distanceToOrigin(x);
    }

    protected double distanceToPosition(Position x, Position y) {
        return Math.sqrt((x.x - y.x) * (x.x - y.x) + (x.y - y.y) * (x.y - y.y) + (x.z - y.z) * (x.z - y.z));
    }

    protected double distanceToOrigin(Position x) {
        return Math.sqrt(x.x * x.x + x.y * x.y + x.z * x.z);
    }

    protected boolean tagBelongs(Alliance team, int id) {
        boolean tagBlue = id > 37;
        boolean teamBlue = team.equals(Alliance.BLUE);
        return tagBlue == teamBlue;
    }




    //step 2: pick the goal point based on which cell is up


    //keeps an angle between -180 and 180
    private static double wrap180(double deg) {
        double d = deg % 360;
        if (d > 180) d -= 360;
        if (d <= -180) d += 360;
        return d;
    }

    private double[] getGoalPoint() {
        if (chosenAlliance == null || upCell == UpCell.UNKNOWN) return null; //dont know yettt
        double x = 58; //(chosenAlliance == Alliance.BLUE) ? BLUE_GOAL_X : RED_GOAL_X;
        boolean high = (upCell == UpCell.AUDIENCE) == AUDIENCE_CELL_IS_HIGH_Y;
        return new double[]{x,
                high ? GOAL_Y_HIGH : GOAL_Y_LOW};
    }

    //steps 3 and 4: where the turret should point (servo degrees), NaN if we cant aim yet
    public double getRoughAim(double poseX, double poseY) {
        Set<List<Integer>> ignoredTags;
        if (chosenAlliance == Alliance.BLUE) {
            ignoredTags = Set.of(RED_LIST);
        } else if (chosenAlliance == Alliance.RED) {
            ignoredTags = Set.of(BLUE_LIST);
        }
        //limits not set yet, dont move

        double[] goal = getGoalPoint();
        if (goal == null) return Double.NaN;

        //angle from the robot to the goal on the field
        double goalAngle = Math.toDegrees(Math.atan2(goal[1] - poseY, goal[0] - poseX));

//        //make it relative to the robot, then to where the turret shoots at center67
//        double relative = wrap180(goalAngle - Math.toDegrees(headingRad) - TURRET_STRAIGHT_OFFSET_DEG);
//        double desired = TURRET_CENTER_DEG + TURRET_DIR * relative;
//
//        //limits, a little inside the real stops
//        double minDeg = Math.min(TURRET_LEFT_END, TURRET_RIGHT_END) + TURRET_LIMIT_MARGIN_DEG;
//        double maxDeg = Math.max(TURRET_LEFT_END, TURRET_RIGHT_END) - TURRET_LIMIT_MARGIN_DEG;
//
//        //same angle can show up as desired, desired + 360, desired - 360
//        //pick the one that fits and is closest to where the turret is
//        turretAtLimit = false;
//        double best = Double.NaN;
//        for (int k = -1; k <= 1; k++) {
//            double cand = desired + 360 * k;
//            if (cand >= minDeg && cand <= maxDeg) {
//                if (Double.isNaN(best) || Math.abs(cand - turretCommandedDeg) < Math.abs(best - turretCommandedDeg)) {
//                    best = cand;
//                }
//            }
//        }
//        //nothing fits = goal is in the dead zone, so go to the closest limit
//        if (Double.isNaN(best)) {
//            best = (Math.abs(wrap180(desired - minDeg)) <= Math.abs(wrap180(desired - maxDeg))) ? minDeg : maxDeg;
//            turretAtLimit = true;
//        }
        //return best;
        return goalAngle;
    }

    public double getTurretServoPosition(double goalAngle, double HeadingDeg) {
        double turretAngleDeg = goalAngle - HeadingDeg;
        if (turretAngleDeg <= -180){
            turretAngleDeg+=360;
        } else if(turretAngleDeg > 180) {
            turretAngleDeg-=360;
        }
        return toServoPos(turretAngleDeg);

    }

    public double toServoPos(double degrees) {
        if(degrees >=180 || degrees < (180-CONSTANTTHINGY) ) {
            return 1;
        }
        degrees %= 360;

        return (degrees + 125.084) / CONSTANTTHINGY;
    }
    protected double getLaunchSpeedRatio(double horizontalDistance) {
        double ratio = horizontalDistance/16;
        double tan = Math.tan(Math.toRadians(LAUNCH_ANGLE_HORIZON_DEGREES));
        return ratio * Math.sqrt((horizontalDistance * tan - 57)/(16*tan - 57));
    }

    public void initializeHardware() {
        servoEncoder = hardwareMap.get(AnalogInput.class, "servo2");
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        //initializeLimelight();
        launchMotor1 = hardwareMap.get(DcMotorEx.class, "launch1");
        launchMotor2 = hardwareMap.get(DcMotorEx.class, "launch2");
        turretServo = hardwareMap.get(Servo.class, "turretServo");
        turretServo2 = hardwareMap.get(Servo.class, "turretServo2");
        turret = new Turret(hardwareMap);
        //initialize motors
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
        transferMotor = hardwareMap.get(DcMotorEx.class, "transfer");

        gate = hardwareMap.get(Servo.class, "gate");
        flowerRamp = hardwareMap.get(Servo.class, "flowerRamp");
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");


        //limelight camera

        limelight = hardwareMap.get(Limelight3A.class, "Ethernet Device");
        light = hardwareMap.get(RevBlinkinLedDriver.class, "light");
        light.setPattern(RevBlinkinLedDriver.BlinkinPattern.BEATS_PER_MINUTE_PARTY_PALETTE);

        //set motors to be energized
        intakeMotor.setMotorEnable();
        launchMotor1.setMotorEnable();
        launchMotor2.setMotorEnable();

        transferMotor.setMotorEnable();

        //Run using encoder
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launchMotor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launchMotor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        //transferMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        //what happens when stopping
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launchMotor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launchMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        //set direction
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        transferMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        launchMotor1.setDirection(DcMotorSimple.Direction.REVERSE);
        launchMotor2.setDirection(DcMotorSimple.Direction.FORWARD);
        for (LynxModule module: hardwareMap.getAll(LynxModule.class)) { //caches reads to keep loop fast
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
    }

    //remembers what we last sent to the hub so we only resend when a value changes
    public void intakeAndTransfer(boolean on) {
        if (on) {
            intakeMotor.setPower(INTAKE_SPEED);
            transferMotor.setPower(TRANSFER_SPEED * .36);
        } else {
            intakeMotor.setPower(0);
            transferMotor.setPower(0);
        }
    }
    public void printTelemetry() {
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
//        telemetry.addData("Intake speed", intakeMotor.getVelocity());
//        telemetry.addData("Transfer speed", transferMotor.getPower());
        telemetry.addData("Average Turret Speed", turret.avgSpeed() );
        telemetry.addData("Launcher 1 PIDF",
                "P: %.2f I: %.2f D: %.2f F: %.2f",
                Turret.KP_1, Turret.KI_1, Turret.KD_1, Turret.KF_1);

        telemetry.addData("Launcher 2 PIDF",
                "P: %.2f I: %.2f D: %.2f F: %.2f",
                Turret.KP_2, Turret.KI_2, Turret.KD_2, Turret.KF_2);
        telemetry.addData("Turret position", turretServo.getPosition());
//        telemetry.addData("Gate Position", (gate.getPosition() == GATE_OPEN) ? "Open" : "Closed");
        telemetry.addData("launch1speed", launchMotor1.getVelocity());
        telemetry.addData("launch2speed", launchMotor2.getVelocity());
        telemetry.addData("Encoder Voltage", servoEncoder.getVoltage());
        //telemetry.addData("Ramp Position",flowerRamp.getPosition() == RAMP_UP ? "Up":"Down");
        //telemetry.addData("Is Hive Scorable", IS_HIVE_SCORABLE());
    }
}