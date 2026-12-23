package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;

@TeleOp(name = "CompetitionTeleOp")
public class CompetitionTeleOp extends BaseOpMode{
    private Follower follower;
    private PoseFactory poseFactory = PoseFactory.degrees();
    private Pose blue_basket_r = poseFactory.of(84,84,0);
    private Pose resetPoint = poseFactory.of(80, 8, 90);
    private Pose autoDriveControl1 = poseFactory.of(0,90,90);
    private Pose autoDriveControl2 = poseFactory.of(20,30,90);

    private double previousError = 0;
    private long previousTime = 0;

    boolean msWasPressed;
    boolean msIsPressed;
    int ballCounter = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        initializeHardware();
        gateServo.setPosition(GATE_CLOSE_POS);
        leftFIServo.setPosition(FLOWER_INTAKE_POS_UP);
        rightFIServo.setPosition(FLOWER_INTAKE_POS_UP);

        //limelight initalize - need to create pipeline zero
        follower = Constants.create(hardwareMap);
//        limelight.pipelineSwitch(0);
//        limelight.setPollRateHz(100);
//        limelight.start();

        follower.setPose(new Pose(
                autoEndX,
                autoEndY,
                autoEndHeading
        ));

        waitForStart();

        while (opModeIsActive()) {
//            telemetry.addData("x", follower.pose().x());
//            telemetry.addData("y", follower.pose().y());
//            telemetry.addData("upper_flywheel: ", upperFlywheelMot.getVelocity());
//            telemetry.addData("lower_flywheel: ", lowerFlywheelMot.getVelocity());
//            telemetry.addData("heading", follower.pose().heading());

//            telemetry.addData("Transfer Motor Power", transferWheelMot.getPower());
//            telemetry.addData("Transfer Current (A)", transferWheelMot.getCurrent(CurrentUnit.AMPS));
//            telemetry.addData("Transfer Velocity (ticks/sec)", transferWheelMot.getVelocity());
//            telemetry.addData("intake current ", intakeMot.getCurrent(CurrentUnit.AMPS));

            Pose currPose = follower.pose();
            DashboardDraw.drawRobot(currPose);

            intakeMot.setPower(gamepad2.left_stick_y);

            // if intake runs, put gate back in its blocking position
            if (Math.abs(gamepad2.left_stick_y) >= 0.05) {
                gatePos = GATE_CLOSE_POS;
            }

            gateServo.setPosition(gatePos);

            if (gamepad2.rightBumperWasPressed()) {
                transferWheelMot.setVelocity(-TRANSFER_SPEED);
            }

            if (gamepad2.a) {
                transferWheelMot.setVelocity(TRANSFER_SPEED);
            } else if (gamepad2.aWasReleased()) {
                transferWheelMot.setVelocity(WHEEL_STOP_SPEED);
            }

            if (gamepad2.dpadUpWasPressed()) {
                rightFIServo.setPosition(FLOWER_INTAKE_POS_UP);
                leftFIServo.setPosition(FLOWER_INTAKE_POS_UP);
            } else if (gamepad2.dpadDownWasPressed()) {
                rightFIServo.setPosition(FLOWER_INTAKE_POS_DOWN);
                leftFIServo.setPosition(FLOWER_INTAKE_POS_DOWN);
            } else if (gamepad2.dpadRightWasPressed()) {
                rightFIServo.setPosition(FLOWER_INTAKE_POS_WIGGLE);
                leftFIServo.setPosition(FLOWER_INTAKE_POS_WIGGLE);
            }


            if (gamepad2.xWasPressed()) {
                transferWheelMot.setVelocity(TRANSFER_SPEED);
                gatePos = GATE_OPEN_POS;
                ballCounter = 0;
            }

            if (gamepad2.yWasPressed()) {
                upperFlywheelMot.setVelocity(upperLauncherSpeed);
                lowerFlywheelMot.setVelocity(lowerLauncherSpeed);
            }

            // allows driver to change launch velocity based on position
            if (gamepad1.dpadUpWasPressed()) {
                upperLauncherSpeed = UPPER_LAUNCHER_SPEED_FAR;
                lowerLauncherSpeed = LOWER_LAUNCHER_SPEED_FAR;
            } else if (gamepad1.dpadDownWasPressed()) {
                upperLauncherSpeed = UPPER_LAUNCHER_SPEED_NEAR;
                lowerLauncherSpeed = LOWER_LAUNCHER_SPEED_NEAR;

            }

            if(gamepad2.bWasPressed()) {
                transferWheelMot.setVelocity(WHEEL_STOP_SPEED);
                lowerFlywheelMot.setVelocity(WHEEL_STOP_SPEED);
                upperFlywheelMot.setVelocity(WHEEL_STOP_SPEED);
                gatePos = GATE_CLOSE_POS;
            }

            // microswitch state is false = pressed, true = unpressed
            msIsPressed = !microswitch.getState();
            if (msIsPressed && !msWasPressed && intakeMot.getPower() > 0.0) {
                ballCounter++;
            }
            msWasPressed = msIsPressed;
            telemetry.addData("ball counter = ", ballCounter);
            telemetry.addData("switch pressed", msIsPressed);

            if(gamepad1.leftBumperWasPressed()){
                Pose dynamicControl1;
                Pose dynamicControl2;
                if(currPose.x() > 72){
                    dynamicControl1 = poseFactory.of(130,90,90);
                    dynamicControl2 = poseFactory.of(130,30,90);
                } else {
                   dynamicControl1 = autoDriveControl1;
                   dynamicControl2 = autoDriveControl2;

                }
                Path autoDriveTo  = curve(currPose, dynamicControl1,dynamicControl2, resetPoint).linear(currPose, resetPoint);
                follower.follow(autoDriveTo);
            }

            if (gamepad1.yWasPressed()) {
                follower.setPose(new Pose(133.5, 8, 0));
            }

            if(!follower.isBusy()) {
                if (Math.abs(gamepad1.left_stick_x) > DRIVING_CONTROL_DEADZONE ||
                        Math.abs(gamepad1.left_stick_y) > DRIVING_CONTROL_DEADZONE ||
                        Math.abs(gamepad1.right_stick_x) > DRIVING_CONTROL_DEADZONE) {

                    follower.stop();
                }

                double slowModeMultiplier = doSLOWMODE();

                double drive = 0;
                double strafe = 0;
                double turn = 0;

                // added a 0.05 deadzone in both directions for driver controls
                if (Math.abs(gamepad1.left_stick_y) > DRIVING_CONTROL_DEADZONE || Math.abs(gamepad1.left_stick_x) > DRIVING_CONTROL_DEADZONE || Math.abs(gamepad1.right_stick_x) > DRIVING_CONTROL_DEADZONE) {
                    drive = -gamepad1.left_stick_y * slowModeMultiplier;
                    strafe = -gamepad1.left_stick_x * slowModeMultiplier;
                }

                if (gamepad1.a) {
//                    LLResult result = limelight.getLatestResult();
//                    turn = visionAim(currPose, result);
//                    telemetry.addData("Aim Mode", "VISION");
                    telemetry.addData("Limelight code is currently ", "commented");

//                    if (result != null && result.isValid() && findTag(result, targetId) != null) {
//                        turn = visionAim(currPose, result);
//                        telemetry.addData("Aim Mode", "VISION");
//                    } else {
//                        turn = autoAim(currPose);
//                        telemetry.addData("Aim Mode", "ODOMETRY");
//                    }

                } else {
                    turn = -gamepad1.right_stick_x * slowModeMultiplier;
                }

//                telemetry.addData("lower flywheel motor: ", lowerFlywheelMot.getVelocity());
//                telemetry.addData("upper flywheel motor: ", upperFlywheelMot.getVelocity());
//                telemetry.addData("Gate Pos", gateServo.getPosition());
//                telemetry.addData("drive:", drive);
//                telemetry.addData("strafe:", strafe);
//                telemetry.addData("turn:", turn);


                // hold the heading of the robot at the turn heading driver has set it to
                // automatic steering correction for driving forward/backward and strafing
//                if (Math.abs(gamepad1.right_stick_x) > 0.05) {
//                    targetHeading = currentHeading;
//                    wasTurning = true;
//                } else {
//                    // set new target heading as soon as driver stops actively turning
//                    if (wasTurning) {
//                        targetHeading = currentHeading;
//                        wasTurning = false;
//                    }
//                }

//                double angleError = targetHeading - currentHeading;
//                // set angle error to be in range 0 to 360 because imu reads from -180 to 180
//                while (angleError > 180)  angleError -= 360;
//                while (angleError < -180) angleError += 360;

//                turn = angleError * kp;

                follower.manual(
                        drive,
                        strafe,
                        turn
                );
            }


            follower.update();
            telemetry.update();

        }
    }


    public double visionAim(Pose currPose, LLResult result) {
        // Determine which basket we are aiming at
        if (currPose.y() < 70.75) {
            chosenGoal = Goal.AUDIENCE;
        } else {
            chosenGoal = Goal.SCORING;
        }

        if (result == null || !result.isValid()) {
            previousTime = 0;
            telemetry.addData("Vision Aim", "No valid result");
            return 0;
        }

        FiducialResult bestTag = null;
        double bestArea = -1;

        // Look through every visible AprilTag
        for (FiducialResult tag : result.getFiducialResults()) {

            boolean correctGroup = isCorrectGroup(tag);

            // Pick the tag with the largest area
            if (correctGroup && tag.getTargetArea() > bestArea) {
                bestTag = tag;
                bestArea = tag.getTargetArea();
            }
        }

        // No suitable tag visible
        if (bestTag == null) {
            previousTime = 0;
            telemetry.addData("Vision Aim", "No basket tags found");
            return 0;
        }

        // Get the offset for the selected tag
        double offset = getTagOffset(bestTag.getFiducialId());

        // Calculate aiming error
        double error = offset - bestTag.getTargetXDegrees();

        telemetry.addData("Selected Tag", bestTag.getFiducialId());
        telemetry.addData("Tag Area", bestArea);
        telemetry.addData("TX Error", error);

        if (Math.abs(error) < LL_AIM_TOLERANCE) {
            previousError = error;
            previousTime = System.nanoTime();

            telemetry.addData("Vision Aim", "ALIGNED");
            return 0;
        }

        long currentTime = System.nanoTime();
        double dt = (currentTime - previousTime) / 1e9;

        double derivative = 0;

        if (previousTime != 0 && dt > 0) {
            derivative = (error - previousError) / dt;
        }

        double turn = LL_AIM_KP * error + LL_AIM_KD * derivative;

        turn = Math.max(-LL_MAX_AIM_POWER,
                Math.min(LL_MAX_AIM_POWER, turn));

        previousError = error;
        previousTime = currentTime;

        telemetry.addData("Derivative", derivative);
        telemetry.addData("Aim Power", turn);

        return turn;
    }

    private static boolean isCorrectGroup(FiducialResult tag) {
        int id = tag.getFiducialId();
        boolean correctGroup = false;

        // Filter for the correct basket
        if (chosenAlliance == Alliance.RED) {

            if (chosenGoal == Goal.AUDIENCE) {
                correctGroup = id >= 35 && id <= 36;
            } else {
                correctGroup = id >= 31 && id <= 32;
            }

        } else {

            if (chosenGoal == Goal.AUDIENCE) {
                correctGroup = id >= 39 && id <= 40;
            } else {
                correctGroup = id >= 43 && id <= 44;
            }
        }
        return correctGroup;
    }


    public double autoAim(Pose currPose) {
        // deciding where to aim
        if (currPose.y() < 70.75) {
            chosenGoal = Goal.AUDIENCE;
        } else {
            chosenGoal = Goal.SCORING;
        }

        if (chosenAlliance == Alliance.RED) {
            if (chosenGoal == Goal.AUDIENCE) {
                aimTargetX = RED_AUDIENCE[0];
                aimTargetY = RED_AUDIENCE[1];
            } else {
                aimTargetX = RED_SCORING[0];
                aimTargetY = RED_SCORING[1];

            }
        } else {
            if (chosenGoal == Goal.AUDIENCE) {
                aimTargetX = BLUE_AUDIENCE[0];
                aimTargetY = BLUE_AUDIENCE[1];
            } else {
                aimTargetX = BLUE_SCORING[0];
                aimTargetY = BLUE_SCORING[1];

            }
        }


        double deltaX = aimTargetX - currPose.x();
        double deltaY = aimTargetY - currPose.y();

        // both targetHeading and headingError are in RADIANS
        double targetHeading = Math.atan2(deltaY, deltaX);
        double headingError = targetHeading - currPose.heading();

        // normalize to -pi to pi
        headingError = Math.atan2(
                Math.sin(headingError),
                Math.cos(headingError)
        );
        double turn = ODOMETRY_AIM_KP * headingError;
        turn = Math.max(-1, Math.min(1, turn));

        telemetry.addData("Target Heading", targetHeading);
        telemetry.addData("Current Heading", currPose.heading());
        telemetry.addData("Current x", currPose.x());
        telemetry.addData("Current y", currPose.y());
        telemetry.addData("Aim x", aimTargetX);
        telemetry.addData("Aim y", aimTargetY);
        telemetry.addData("chosen alliance", chosenAlliance);
        telemetry.addData("chosen goal", chosenGoal);
        telemetry.addData(" Turn Power", turn);


        return turn;

    }


    private double getTagOffset(int id) {
        switch (id) {
            case 30: return 0;
            case 31: return 0;
            case 32: return 0;
            case 33: return 0;

            case 34: return 0;
            case 35: return 0;
            case 36: return 0;
            case 37: return 0;

            case 38: return 0;
            case 39: return 0;
            case 40: return 0;
            case 41: return 0;

            case 42: return 0;
            case 43: return 0;
            case 44: return 0;
            case 45: return 0;

            default: return 0;
        }
    }



    public double doSLOWMODE() {
        if (gamepad1.right_trigger != 0) {
            return ((-gamepad1.right_trigger + 1)/2) + 0.5;
        } else {
            return 1;
        }
    }

}


