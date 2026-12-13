package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Collections;
import java.util.List;
import java.util.Set;


@Config
@TeleOp(name = "417 Teleop with Limelight")
public class CompetitionTeleOpWithLimelight extends BaseOpMode {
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
    boolean turretOn = true;
    boolean turretForward = true;
    boolean lastLeftBumper = false;


    public static double LIMELIGHT_TX_GAIN = 1.0;

    //private AutoAim autoAim;
    @Override
    public void runOpMode() throws InterruptedException {
        //where everything gets initialized
        follower = Constants.create(hardwareMap);
        initializeHardware();
        //Auto Aim
        //variable that contains the value which the robot heading will turn

        //limelight.pipelineSwitch(0);
        limelight.start();
        //autoAim = new AutoAim();
        //driver press st art on DS
        waitForStart();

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
            turret.updateLauncherPidf();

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

                double targetAngle = roughAim;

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

                if (bothTagsDetected) {

                    double centerTX = (tx1 + tx2) / 2.0;

                    targetAngle += centerTX * LIMELIGHT_TX_GAIN;

                    telemetry.addData("Tag 1 TX", tx1);
                    telemetry.addData("Tag 2 TX", tx2);
                    telemetry.addData("Center TX", centerTX);

                }

                // Convert angle to servo position
                double turretServoPosition = getTurretServoPosition(
                        targetAngle,
                        Math.toDegrees(follower.pose().heading())
                );

                if (turretOn) {
                    turret.servoPosition(turretServoPosition);
                }

                telemetry.addData("Target Tags", tag1 + ", " + tag2);
                telemetry.addData("Both Tags Detected", bothTagsDetected);
                telemetry.addData("Target Angle", targetAngle);
                telemetry.addData("Servo Position", turretServoPosition);

            } else {
                // midpoint = (70.75, 70.75)
                follower.pose().x();
                follower.pose().y();
                double xToOrigin = follower.pose().x() - 72;
                double yToOrigin = follower.pose().y() - 72;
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
//                t   urret.faceBackward();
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

            //lastLeftBumper = currentLeftBumper;

            //turretIsFast();
            // Hold Y to launch

            //flower intake up and down controls
            // Flower intake up and down controls

            if (gamepad2.dpad_down) {
                flowerRamp.getController().pwmEnable();
                flowerRamp.setPosition(RAMP_DOWN);
                rampMoving = false;
            }

            if (gamepad2.dpad_up && !lastDpadUp) {
                flowerRamp.getController().pwmEnable();
                flowerRamp.setPosition(RAMP_UP);
                timer.reset();//
                rampMoving = true;
            }
//            if (rampMoving && timer.milliseconds() >= 700) {
//                flowerRamp.getController().pwmDisable();
//                telemetry.addLine("DISABLEDDDD");
//                rampMoving = false;
//            }

            lastDpadUp = gamepad2.dpad_up;
            if (gamepad1.left_bumper) {
                follower.setPose(new Pose(7.75, 144 - 8.5, Math.toRadians(-90)));
            }
            if (gamepad1.right_bumper) {
                follower.setPose(new Pose(7.75, 8.5, Math.toRadians(90)));
            }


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
            telemetry.addData("Field-centric drive: ", fieldCentric);
            telemetry.addData("FC correction angle: ", fieldCentricCorrectionFactor);
            telemetry.addData("Turret Target heading", turretRelative);
            telemetry.addData("Sotm is active", sotm);
            telemetry.update();

        }
    }

    public double getRoughAim(double poseX, double poseY, List<Integer> allianceTags) {
//        List<Integer> RED_LIST = List.of(30, 31, 32, 33, 34, 35, 36, 37);
//        List<Integer> BLUE_LIST =List.of(38, 39, 40, 41, 42, 43, 44, 45);
        LLResult result = limelight.getLatestResult();

        if (result != null && result.isValid()) {
            List<FiducialResult> fiducials = result.getFiducialResults();
            for (FiducialResult tag : fiducials) {
                int id = tag.getFiducialId();

                // Skip any tag on your exclusion list TODO: commented out below
//                    if (ignoredTags.contains(id)) {
//                        continue;
//                    }
                if (!allianceTags.contains(id)) {
                    continue;
                }
                double tx = tag.getTargetXDegrees();
                double ty = tag.getTargetYDegrees();
                telemetry.addData("Valid Tag " + id, "tx: %.2f, ty: %.2f", tx, ty);
                break;
            }

            double tx = result.getTx();
            double currentHeadingInDegrees = Math.toDegrees(follower.pose().heading());
            turret.turnAbsolute(follower.pose().heading(), currentHeadingInDegrees - tx);
            telemetry.addData("Tag TX", tx);

        } else {
            // midpoint = (70.75, 70.75)
            follower.pose().x();
            follower.pose().y();
            double xToOrigin = follower.pose().x() - 70.75;
            double yToOrigin = follower.pose().y() - 70.75;
            double angleInRadian = Math.atan2(yToOrigin, xToOrigin);
            double convertRadiansIntoDegrees = Math.toDegrees(angleInRadian);
            turret.turnAbsolute(follower.pose().heading(), convertRadiansIntoDegrees + 180);
            telemetry.addData("Robot target heading", convertRadiansIntoDegrees + 180);
        }
        return 0;
    }

    public double doSLOWMODE() {
        if (gamepad1.right_trigger != 0) {
            return ((-gamepad1.right_trigger + 1) / 2) + 0.5;
        } else {
            return 1;
        }
    }
}