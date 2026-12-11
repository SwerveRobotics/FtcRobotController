package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import java.util.List;

@TeleOp(name = "CompetitionTeleOp")
public class CompetitionTeleOp extends BaseOpMode{
    private Follower follower;
    private PoseFactory poseFactory = PoseFactory.degrees();
    private Pose blue_basket_r = poseFactory.of(84,84,0);
    private Pose resetPoint = poseFactory.of(80, 8, 90);
    private Pose autoDriveControl1 = poseFactory.of(0,90,90);
    private Pose autoDriveControl2 = poseFactory.of(20,30,90);

    // PID constants — starting values for testing, limelight stuff
    private static final double AIM_KP = 0.02;
    private static final double AIM_KD = 0.001;

    private static final double AIM_TOLERANCE = 1.0;
    private static final double MAX_AIM_POWER = 0.30;

    private double previousError = 0;
    private long previousTime = 0;
    int RED_NEAR_TAG_ID  = 34;
    int RED_FAR_TAG_ID = 30;
    int BLUE_FAR_TAG_ID = 38;
    int  BLUE_NEAR_TAG_ID = 42;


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

        // for imu heading correction on strafing
        double targetHeading = 0;
        boolean wasTurning = false;
        double kp = 0.03;
        int button_count = 0;
        double servo_pos = 0.0;

        // set position to 0 in init
//        gateServo.setPower(GATE_KP * (gateServoFeedback.getVoltage()-GATE_VOLTS[0]));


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
//                gateIndex = 0;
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
//                gateServo.setPosition(GATE_OPEN_POS);
                gatePos = GATE_OPEN_POS;
            }
//                gateIndex++;
//                if (gateIndex >= GATE_VOLTS.length) {
//                    gateIndex = 0;
//                }
//            }
//            double targetVoltage = GATE_VOLTS[gateIndex];
//            double currentVoltage = gateServoFeedback.getVoltage();
//            gateError = currentVoltage - targetVoltage;

//            gateServo.setPower(GATE_KP * gateError);
            // current check
//            if(currentVoltage >= 3.25 || currentVoltage <= 0.04) {
//                gateServo.setPower(0.0);
//            }

            // prevents gate from being pushed too far and doing a full revolution to get back
//            if(Math.abs(gateError) < GATE_VOLT_TOLERANCE) {
////                gateServo.setPower(0.0);
//            }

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
                gateServo.setPosition(GATE_CLOSE_POS);
            }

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

                    // Auto aim while button is held
//                    int targetId = getTargetTagID(currPose);
//                    turn = visionAim(targetId);
                    turn = autoAim(currPose);

                } else {

                    // Normal manual turning
                    turn = -gamepad1.right_stick_x * slowModeMultiplier;
                }


//                telemetry.addData("turn: ", turn );
//                telemetry.addData("lower flywheel motor: ", lowerFlywheelMot.getVelocity());
//                telemetry.addData("upper flywheel motor: ", upperFlywheelMot.getVelocity());
//                telemetry.addData("gate servo fb: ", gateServoFeedback.getVoltage());
//                telemetry.addData("Gate Target", targetVoltage);
//                telemetry.addData("Gate Current", currentVoltage);
//                telemetry.addData("Gate Index", gateIndex);
                telemetry.addData("drive:", drive);
                telemetry.addData("strafe:", strafe);
                telemetry.addData("turn:", turn);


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

    public double visionAim(int targetID) {

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            telemetry.addData("Vision Aim", "No valid result");
            return 0;
        }

        FiducialResult target = findTag(result, targetID);

        if (target == null) {
            telemetry.addData("Vision Aim", "Target not found");
            return 0;
        }

        double error = target.getTargetXDegrees();

        if (Math.abs(error) < AIM_TOLERANCE) {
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

        double turn =
                AIM_KP * error + AIM_KD * derivative;

        turn = Math.max(
                -MAX_AIM_POWER,
                Math.min(MAX_AIM_POWER, turn)
        );

        previousError = error;
        previousTime = currentTime;

        telemetry.addData("Target ID", targetID);
        telemetry.addData("TX Error", error);
        telemetry.addData("Derivative", derivative);
        telemetry.addData("Aim Power", turn);

        return turn;
    }
    private FiducialResult findTag(LLResult result, int targetID) {
        if (result == null || !result.isValid()) {
            return null;
        }
        for (FiducialResult tag : result.getFiducialResults()) {
            if (tag.getFiducialId() == targetID) {
                return tag;
            }
        }
        return null;
    }


    private int getTargetTagID(Pose currPose) {

        if (currPose.y() < 70.75) {
            chosenGoal = Goal.NEAR;
        } else {
            chosenGoal = Goal.FAR;
        }

        if (chosenAlliance == Alliance.RED) {

            if (chosenGoal == Goal.NEAR) {
                return RED_NEAR_TAG_ID;
            } else {
                return RED_FAR_TAG_ID;
            }

        } else {

            if (chosenGoal == Goal.NEAR) {
                return BLUE_NEAR_TAG_ID;
            } else {
                return BLUE_FAR_TAG_ID;
            }
        }
    }
    public double autoAim(Pose currPose) {
        // deciding where to aim
        if (currPose.y() < 70.75) {
            chosenGoal = Goal.NEAR;
        } else {
            chosenGoal = Goal.FAR;
        }

        if (chosenAlliance == Alliance.RED) {
            if (chosenGoal == Goal.NEAR) {
                aimTargetX = RED_NEAR[0];
                aimTargetY = RED_NEAR[1];
            } else {
                aimTargetX = RED_FAR[0];
                aimTargetY = RED_FAR[1];

            }
        } else {
            if (chosenGoal == Goal.NEAR) {
                aimTargetX = BLUE_NEAR[0];
                aimTargetY = BLUE_NEAR[1];
            } else {
                aimTargetX = BLUE_FAR[0];
                aimTargetY = BLUE_FAR[1];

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
        double turn = AUTO_AIM_KP * headingError;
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

    public double doSLOWMODE() {
        if (gamepad1.right_trigger != 0) {
            return ((-gamepad1.right_trigger + 1)/2) + 0.5;
        } else {
            return 1;
        }
    }

}


