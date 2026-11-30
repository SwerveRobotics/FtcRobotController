package org.firstinspires.ftc.teamcode;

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

import java.util.Collections;
import java.util.List;
import java.util.Set;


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
    boolean sotm = false;
    double forward;
    double lateral;
    double turn;
    double fieldCentricCorrectionFactor = 0;
    private boolean turning = false;
    private double targetHeading = 0;
    private DrivePowers fcPowers;
    private double turretRelative;


    public static double TX_KP = 0.3;      // how strongly tx moves the turret (like KP)
    public static double TX_SIGN = 1;      // flip to -1 if it turns the wrong way
    private double tagTrim = 0.3;            // current fine-tune, in servo units
    private boolean tagMode = false;

    //private AutoAim autoAim;
    @Override
    public void runOpMode() throws InterruptedException {
        //where everything gets initialized
        follower = Constants.create(hardwareMap);
        initializeHardware();
        //Auto Aim
        //variable that contains the value which the robot heading will turn

        limelight.start();
        //autoAim = new AutoAim();
        //driver press st art on DS
        waitForStart();

        turret.faceForward();


        //TODO: commented out RED_LIST
        follower.setPose(PoseStorage.endPose);
        chosenAlliance = PoseStorage.chosenAlliance;
        //flowerRamp.setPosition(RAMP_UP);
        targetPose = Pose.zero();
        //Set<List> ignoredTags = Set.of(RED_LIST);
        Set<List<Integer>> ignoredTags = Collections.emptySet();
        if (chosenAlliance == Alliance.BLUE) {
            ignoredTags = Set.of(RED_LIST);
            fieldCentricCorrectionFactor = 0;
        } else if (chosenAlliance == Alliance.RED) {
            fieldCentricCorrectionFactor = 180;
            ignoredTags = Set.of(BLUE_LIST);
        }

        while (opModeIsActive()) {
            turret.updateLauncherPidf();


            LLResult result = limelight.getLatestResult();
            //LLResult result = null;

            if (result != null && result.isValid()) {
                List<FiducialResult> fiducials = result.getFiducialResults();
                for (FiducialResult tag : fiducials) {
                    int id = tag.getFiducialId();

                    // Skip any tag on your exclusion list TODO: commented out below
                    if (ignoredTags.contains(id)) {
                        continue;
                    }
                    double tx = tag.getTargetXDegrees();
                    double ty = tag.getTargetYDegrees();
                    telemetry.addData("Valid Tag " + id, "tx: %.2f, ty: %.2f", tx, ty);
                }

                double tx = result.getTx();
                double currentHeadingInDegrees = Math.toDegrees(follower.pose().heading());
                double turretServoPosition = getTurretServoPosition(getRoughAim(follower.pose().x(), follower.pose().y()), currentHeadingInDegrees);
                //turret.servoPosition(turretServoPosition);
                telemetry.addData("Tag TX", tx);

            } else {
                // midpoint = (70.75, 70.75)
                double xToOrigin = follower.pose().x() - 70.75;
                double yToOrigin = follower.pose().y() - 70.75;
                double robotx = follower.pose().x();
                double roboty = follower.pose().y();
                double angleInRadian = Math.atan2(yToOrigin, xToOrigin);
                double convertRadiansIntoDegrees = Math.toDegrees(angleInRadian);
                Velocity velocity = follower.velocity();
                double xVelocity = velocity.vx;
                double yVelocity = velocity.vy;
                telemetry.addData("xv", xVelocity);
                telemetry.addData("yv", yVelocity);
                if (sotm) {
                    robotx += (xVelocity * .45);
                    roboty += (yVelocity * .45);
                }
                double turretServoPosition = getTurretServoPosition(
                        getRoughAim(robotx, roboty),
                        Math.toDegrees(follower.pose().heading())
                );
                //turret.servoPosition(turretServoPosition);
            }
            // A button toggles tag fine-tune on/off
            if (gamepad2.aWasPressed()) {
                tagMode = !tagMode; //true
                tagTrim = 0;  // reset the correction every time it flips
            }
            double aim = getTurretServoPosition(getRoughAim(follower.pose().x(), follower.pose().y()),
                    Math.toDegrees(follower.pose().heading()));

// STAGE 2: fine-tune the aim using the Limelight AprilTag
            String tagStatus = "off";
            if (tagMode) {
                tagStatus = "no tag";  // stays this way if the Limelight sees nothing useful
                //LLResult result = limelight.getLatestResult();
                if (result != null && result.isValid()) {  // skip if no data
                    for (FiducialResult tag : result.getFiducialResults()) {
                        // only look at our alliance's goal tag (20 = blue, 24 = red)
                        if (tagBelongs(chosenAlliance, tag.getFiducialId())) {
                            // tx = how many degrees off-center the tag is.
                            // Nudge the trim by that amount (degrees -> servo units)
                            tagTrim += TX_SIGN * TX_KP * tag.getTargetXDegrees() / 305.084;
                            tagStatus = "tx " + tag.getTargetXDegrees();
//                            break;  // found it, stop looking
                        }
                    }
                }
            }

// debug info on the Driver Hub
            telemetry.addData("Tag", tagStatus);
            telemetry.addData("Aim / trim", "%.3f / %.3f", aim, tagTrim);

// send to the turret: odometry aim + tag correction, clamped to 0-1.
// If aim is NaN (goal not set), don't move the turret.
            if (!Double.isNaN(aim)) {
                turret.servoPosition(Math.max(0, Math.min(1, aim + tagTrim)));
            }

            //LAUNCH AND INTAKE CONTROLS

            //when left stick is pushed up set velocity
            if (gamepad1.bWasPressed()) {
                sotm = !sotm;
            }
            if (gamepad2.left_stick_y > 0.05) {
                intakeMotor.setPower(INTAKE_SPEED);
                transferMotor.setPower(0);
                gate.setPosition(GATE_CLOSED);

            } else if (gamepad2.left_stick_y < -0.05) {

                intakeMotor.setPower(-INTAKE_SPEED);

                transferMotor.setPower(-TRANSFER_SPEED);
                gate.setPosition(GATE_CLOSED);


//launching!
            } else if (gamepad2.y) {
                intakeMotor.setPower(INTAKE_SPEED);//was slower by .5 before
                transferMotor.setPower(TRANSFER_SPEED);
                gate.setPosition(GATE_OPEN);

            } else {
                intakeMotor.setPower(0);
                transferMotor.setPower((0));
                gate.setPosition(GATE_CLOSED);
            }
            //launching controls

            if (gamepad2.rightTriggerWasPressed()) {
                turret.setVelocity(VELOCITY, VELOCITY);
            } else if (gamepad2.left_trigger_pressed) {
                turret.setVelocity(0, 0);
            }


            if(gamepad2.right_bumper){
                turret.faceForward();
            } else if (gamepad2.left_bumper) {
                turret.faceBackward();
            }

            // Hold Y to launch

            //flower intake up and down controls
            // Flower intake up and down controls

//            if (gamepad2.dpad_down) {
//                flowerRamp.getController().pwmEnable();
//                flowerRamp.setPosition(RAMP_DOWN);
//                rampMoving = false;
//            }
//
//            if (gamepad2.dpad_up && !lastDpadUp) {
//                flowerRamp.getController().pwmEnable();
//                timer.reset();//                flowerRamp.setPosition(RAMP_UP);
//                rampMoving = true;
//            }
//            if (rampMoving && timer.milliseconds() >= 700) {
//                flowerRamp.getController().pwmDisable();
//                telemetry.addLine("DISABLEDDDD");
//                rampMoving = false;
//            }

            lastDpadUp = gamepad2.dpad_up;
            if (gamepad1.left_bumper) {
                fieldCentricCorrectionFactor = -follower.pose().heading();
            }
            if (gamepad1.right_bumper) {
                follower.setPose(new Pose(8.5, 8.5, Math.toRadians(90)));
            }


/*
            if (gamepad1.right_bumper && autoA            //TODO: Auto Aim :)
im != null) {
                amountToTurn = AutoAim().getOffset();
                telemetry.addData("AutoAim", "ON");
                telemetry.addData("amountToTurn", amountToTurn);
            } else {
                amountToTurn = turn;
                telemetry.addData("AutoAim", "OFFFF");
            }

 */


            double headingError = targetHeading - follower.pose().heading();

            if (turning) {
                // Stop the  turn when the robot is around 2 degrees of the target(which is 30 degrees)
                if (Math.abs(headingError) < 2) {
                    turning = false;
                    turn = 0;
                } else {
                    // Calculate turn power based on heading error, limiting it between -0.5 and 0.5
                    turn = Math.max(-0.5, Math.min(0.5, headingError * 1.5));
                    //turn = Math.max(-0.5, Math.min(0.5, -headingError * 1.5));
                }
            }
            //TURRET HEADING
//            if (Math.abs(gamepad2.right_stick_x) > 0.05) {
//                if(turretRelative < 0) {
//                    turretRelative += 360;
//                }
//                if (turretRelative > 360) {
//                    turretRelative -= 360;
//                }
//                turretRelative += -7*gamepad2.right_stick_x;
//                turret.turnRelative(turretRelative);
//
//            }
            //updateTurret(follower.pose().x(), follower.pose().y(), Math.toRadians(follower.pose().heading()));
            //MOVE ROBOT!!!!!!!!!!!!!
            //read controller inputs
            forward = -gamepad1.left_stick_y * doSLOWMODE();
            lateral = -gamepad1.left_stick_x * doSLOWMODE();
            if (!turning) {
                turn = -gamepad1.right_stick_x * doSLOWMODE();
            }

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
            printTelemetry();
            //add telemetry on driver station X, Y, Heading follower.pose.getheading .getY  .getX
            telemetry.addData("KF: ", KF);
            telemetry.addData("Field-centric drive: ", fieldCentric);
            telemetry.addData("FC correction angle: ", fieldCentricCorrectionFactor);
            telemetry.addData("Turret Target heading", turretRelative);

            telemetry.update();

        }
    }

    public double doSLOWMODE() {
        if (gamepad1.right_trigger != 0) {
            return ((-gamepad1.right_trigger + 1) / 2) + 0.5;
        } else {
            return 1;
        }
    }
}