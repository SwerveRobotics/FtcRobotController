package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.Turret.VELOCITY_1;
import static org.firstinspires.ftc.teamcode.Turret.VELOCITY_2;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.lang.Math;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;

import org.firstinspires.ftc.teamcode.menu.MenuFinishedButton;
import org.firstinspires.ftc.teamcode.menu.MenuHeader;
import org.firstinspires.ftc.teamcode.menu.MenuInput;
import org.firstinspires.ftc.teamcode.menu.MenuSlider;
import org.firstinspires.ftc.teamcode.menu.TextMenu;

import java.util.Collections;
import java.util.List;
import java.util.Set;

import com.loonybot.sidekick.Sidekick;
@Config
@TeleOp(name = "417 Teleop")
public class CompetitionTeleOp extends BaseOpMode {
    //variables
    ElapsedTime timer = new ElapsedTime();
    boolean rampMoving = false;
    boolean lastDpadUp = false;
    double targetX;
    double targetY;
    Pose targetPose;
    boolean fieldCentric = false;
    boolean sotm = true;
    double forward;
    double lateral;
    double turn;
    double fieldCentricCorrectionFactor = 0;
    private boolean turning = false;
    private double targetHeading = 0;
    private DrivePowers fcPowers;
    private double turretRelative;
    boolean turretOn = true;
    boolean turretForward = true;
    boolean lastLeftBumper = false;
    //-------------------------------
    public static double LIMELIGHT_TX_GAIN = 1.0; //not really used
    public static double LL_KP = 0.1;
    public static double LL_MAX_OFFSET_DEG = 15;

    private double limelightOffset = 0;
    private double lastLLTimestamp = -1;
    private int autoShootPeriod;

//-----------------------
// values the loop saves for printModeTelemetry()
private boolean tLLActive = false;
    private double tCenterTX = Double.NaN;
    private int tTag1, tTag2;
    private boolean tBothTags;
    private double tTargetAngle, tServoPos, tXVel, tYVel;
    //public static double LIMELIGHT_TX_GAIN = 1.0;
    //private AutoAim autoAim;
    @Override
    public void runOpMode() throws InterruptedException {
        //where everything gets initialized
        follower = Constants.create(hardwareMap);
        initializeHardware();
        //Auto Aim
        //variable that contains the value which the robot heading will turn

        limelight.start();
        //driver press st art on DS
        waitForStart();
        TextMenu menu = new TextMenu();
        MenuInput menuInput = new MenuInput(MenuInput.InputType.CONTROLLER);
        menu.add(new MenuHeader("Telemetry Setup"))
                .add("SpeedMode", SpeedMode.class)
                .add()
                .add("finishButton", new MenuFinishedButton());
        while (!menu.isCompleted() && !isStopRequested()) {
            // get x, y (stick) and select (A) input from controller
            // this is x, y (wasd) and select (enter) on the keyboard
            menuInput.update(gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.a);
            menu.updateWithInput(menuInput);

            // display the updated menu
            for (String line : menu.toListOfStrings()) {
                telemetry.addLine(line); // but with appropriate printing method
            }
            telemetry.update();
        }
        speed = menu.getResult(SpeedMode.class, "SpeedMode");
        switch (speed) {
            case COMP:       telemetryPeriod = 25; break;
            case DEBUG:      telemetryPeriod = 15; break;
            case PID_TUNING: telemetryPeriod = 15; break;
        }
        turret.faceForward();


        //TODO: commented out RED_LIST
        follower.setPose(PoseStorage.endPose);
        chosenAlliance = PoseStorage.chosenAlliance;
        flowerRamp.setPosition(RAMP_UP);
        targetPose = Pose.zero();
        //Set<List> ignoredTags = Set.of(RED_LIST);
        Set<List<Integer>> ignoredTags = Collections.emptySet();
        if (chosenAlliance == Alliance.BLUE) {
            ignoredTags = Set.of(RED_LIST);
        } else if (chosenAlliance == Alliance.RED) {
            ignoredTags = Set.of(BLUE_LIST);
        }

        while (opModeIsActive()) {
            if (follower.pose().y() > 72) {
                upCell = UpCell.AUDIENCE;
            } else {
                upCell = UpCell.SCORING_TABLE;
            }
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid() && !sotm) {

                // Normal odometry-based rough aiming
                double roughAim = getRoughAim(
                        follower.pose().x(),
                        follower.pose().y()
                );

                //double targetAngle = roughAim;

                // Select the two inner AprilTags
                int tag1;
                int tag2;

                if (chosenAlliance == Alliance.RED) {
                    if (follower.pose().y() < 72) {
                        tag1 = 35;
                        tag2 = 36;
                    } else {
                        tag1 = 32;
                        tag2 = 31;
                    }
                } else {
                    if (follower.pose().y() < 72) {
                        tag1 = 39;
                        tag2 = 40;
                    } else {
                        tag1 = 44;
                        tag2 = 43;
                    }
                }

                double tx1 = Double.NaN;
                double tx2 = Double.NaN;

                List<FiducialResult> fiducials = result.getFiducialResults();

                // Find both AprilTags
                for (FiducialResult tag : fiducials) {

                    int id = tag.getFiducialId();

                    if (id == tag1) {
                        tx1 = tag.getTargetXDegrees();
                    }

                    if (id == tag2) {
                        tx2 = tag.getTargetXDegrees();
                    }
                }

                // Fine-tune using the midpoint between the tags
                boolean bothTagsDetected =
                        !Double.isNaN(tx1) && !Double.isNaN(tx2);

                // Only update the correction on a NEW camera frame
                if (bothTagsDetected && result.getTimestamp() != lastLLTimestamp) {
                    lastLLTimestamp = result.getTimestamp();

                    double centerTX = (tx1 + tx2) / 2.0;
                    limelightOffset += centerTX * LL_KP;   // flip to -= if it runs away
                    limelightOffset = Math.max(-LL_MAX_OFFSET_DEG,
                            Math.min(LL_MAX_OFFSET_DEG, limelightOffset));

                    tCenterTX = centerTX;
                }

                double targetAngle = roughAim + limelightOffset;

                // Convert angle to servo position
                double turretServoPosition = getTurretServoPosition(
                        targetAngle,
                        Math.toDegrees(follower.pose().heading())
                );

                if (turretOn) {
                    turret.servoPosition(turretServoPosition);
                }
                tLLActive = true;
                tTag1 = tag1;
                tTag2 = tag2;
                tBothTags = bothTagsDetected;
                tTargetAngle = targetAngle;
                tServoPos = turretServoPosition;

            } else {
                double robotx = follower.pose().x();
                double roboty = follower.pose().y();
                Velocity velocity = follower.velocity();
                double xVelocity = velocity.vx;
                double yVelocity = velocity.vy;
                tLLActive = false;
                tXVel = xVelocity;
                tYVel = yVelocity;
                if (sotm) {
                    robotx += (xVelocity * sotmConstant);
                    roboty += (yVelocity * sotmConstant);
                }
                double turretServoPosition = getTurretServoPosition(
                        getRoughAim(robotx, roboty),
                        Math.toDegrees(follower.pose().heading())
                );
                if (turretOn) {
                    turret.servoPosition(turretServoPosition);
                }
            }


            //LAUNCH AND INTAKE CONTROLS

            //when left stick is pushed up set velocity
            if (gamepad1.b) {
                sotm = true;
            } else {
                sotm = false;
            }
            if (gamepad2.y) {
                intakeMotor.setPower(INTAKE_SPEED);//was slower by .5 before
                transferMotor.setPower(TRANSFER_SPEED);
                gate.setPosition(GATE_OPEN);


                //put the velocity back to normal


            } else if (gamepad2.left_stick_y > 0.05) {
                intakeMotor.setPower(INTAKE_SPEED);
                transferMotor.setPower(0);
                gate.setPosition(GATE_CLOSED);

            } else if (gamepad2.left_stick_y < -0.05) {

                intakeMotor.setPower(-INTAKE_SPEED);

                transferMotor.setPower(-TRANSFER_SPEED);
                gate.setPosition(GATE_CLOSED);
            } else {
                intakeMotor.setPower(0);
                transferMotor.setPower((0));
                gate.setPosition(GATE_CLOSED);
            }
            //launching controls

            if (gamepad2.rightTriggerWasPressed()) {
                turret.setVelocity(turret.VELOCITY_1, turret.VELOCITY_2);
            } else if (gamepad2.left_trigger_pressed) {
                turret.setVelocity(0, 0);
            }

            if (gamepad2.dpad_left && turretOn) {
                turretOn = false;
            } else if (gamepad2.dpad_right && !turretOn) {
                turretOn = true;
            }
//            if(gamepad2.right_bumper && !turretOn){
//               turret.faceForward();
//            } else if (gamepad2.left_bumper && !turretOn) {
//                turret.faceBackward();
//            }
            //boolean currentLeftBumper = gamepad2.left_bumper;

//            if (gamepad2.leftBumperWasPressed() && !turretOn) {
//                    turret.faceForward();
//            } else {
//                    turret.faceBackward();
//            }
            if (gamepad2.leftBumperWasPressed() && !turretOn) {
                if (turretForward) {
                    turret.faceBackward();
                    turretForward = false;
                } else {
                    turret.faceForward();
                    turretForward = true;
                }
            }


            // Flower intake up and down controls

            if (gamepad2.dpad_down) {
                flowerRamp.setPosition(RAMP_DOWN);
            }

            if (gamepad2.dpad_up && !lastDpadUp) {
                flowerRamp.setPosition(RAMP_UP);
            }

            lastDpadUp = gamepad2.dpad_up;
            if (gamepad1.right_bumper) { //Reset odometry
                if (chosenAlliance.equals(Alliance.RED)) {
                    follower.setPose(new Pose(144 - 36, 72, Math.toRadians(0)));
                } else {
                    follower.setPose(new Pose(36, 72, Math.toRadians(180)));
                }
            }


            double headingError = targetHeading - follower.pose().heading();


            forward = -gamepad1.left_stick_y * doSLOWMODE();
            lateral = -gamepad1.left_stick_x * doSLOWMODE();
            turn = -gamepad1.right_stick_x * doSLOWMODE();

            if (gamepad1.yWasPressed()) {
                fieldCentric = !fieldCentric;
            }
            if (!fieldCentric) {
                follower.manual(forward, lateral, turn);
            } else { //do math to make robot drive correctly
//                double t = Math.toRadians(follower.pose().heading() + fieldCentricCorrectionFactor);
//                follower.manual(forward * Math.cos(t) - lateral * Math.sin(t),
//                        forward * Math.sin(t) + lateral* Math.cos(t),
//                        turn);
                fcPowers = ManualDrive.fieldCentric(forward, lateral, turn, follower.pose().heading(), fieldCentricCorrectionFactor);
                follower.manual(fcPowers);
            }


            follower.update();
            if (speed == SpeedMode.PID_TUNING) {
                turret.updateLauncherPidf(); // applies Dashboard edits to the motors
            }
            if (loops % telemetryPeriod == 0) {
                printModeTelemetry();
                telemetry.update();
            }
            loops++;
        }
    }

    public double doSLOWMODE() {
        if (gamepad1.right_trigger != 0) {
            return ((-gamepad1.right_trigger + 1) / 2) + 0.5;
        } else {
            return 1;
        }
    }
    private void printModeTelemetry() {
        switch (speed) {
            case COMP:
                telemetry.addData("Sotm is active", sotm);
                telemetry.addData("Auto Turret", turretOn);
                telemetry.addData("X", follower.pose().x());
                telemetry.addData("Y", follower.pose().y());
                telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
                telemetry.addData("launch1speed", launchMotor1.getVelocity());
                telemetry.addData("launch2speed", launchMotor2.getVelocity());
                break;

            case DEBUG:
                printTelemetry(); // X, Y, Heading, turret position, launch speeds, encoder voltage
                telemetry.addData("Field-centric drive: ", fieldCentric);
                telemetry.addData("FC correction angle: ", fieldCentricCorrectionFactor);
                telemetry.addData("Sotm is active", sotm);
                telemetry.addData("Auto Turret", turretOn);
                if (tLLActive) {
                    telemetry.addData("LL offset", limelightOffset);
                    telemetry.addData("Center TX", tCenterTX);
                    telemetry.addData("Target Tags", tTag1 + ", " + tTag2);
                    telemetry.addData("Both Tags Detected", tBothTags);
                    telemetry.addData("Target Angle", tTargetAngle);
                    telemetry.addData("Servo Position", tServoPos);
                } else {
                    telemetry.addData("xv", tXVel);
                    telemetry.addData("yv", tYVel);
                }
                break;

            case PID_TUNING:
                telemetry.addData("Target 1 (commanded)", Turret.targetVel1);
                telemetry.addData("Actual 1", launchMotor1.getVelocity());

                telemetry.addData("Target 2 (commanded)", Turret.targetVel2);
                telemetry.addData("Actual 2", launchMotor2.getVelocity());

                telemetry.addData("Launcher 1 PIDF",
                        "P: %.2f  I: %.2f  D: %.2f  F: %.2f",
                        Turret.KP_1, Turret.KI_1, Turret.KD_1, Turret.KF_1);

                telemetry.addData("Launcher 2 PIDF",
                    "P: %.2f I: %.2f D: %.2f F: %.2f",
                        Turret.KP_2, Turret.KI_2, Turret.KD_2, Turret.KF_2);

//
//                PIDFCoefficients a1 = launchMotor1.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
//                PIDFCoefficients a2 = launchMotor2.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
//                telemetry.addData("Applied PIDF 1", "%.2f %.2f %.2f %.2f", a1.p, a1.i, a1.d, a1.f);
//                telemetry.addData("Applied PIDF 2", "%.2f %.2f %.2f %.2f", a2.p, a2.i, a2.d, a2.f);

                telemetry.addData("At speed", turret.isFast());
                break;
        }
    }
}