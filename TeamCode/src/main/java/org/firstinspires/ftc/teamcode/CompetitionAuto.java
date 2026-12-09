package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;


import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

//limelight imports



import static com.pedropathing.api.Paths.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.menu.MenuHeader;
import org.firstinspires.ftc.teamcode.menu.MenuInput;
import org.firstinspires.ftc.teamcode.menu.TextMenu;

@Autonomous(name = "AutoPath", group = "Autonomous")

public class CompetitionAuto extends BaseOpMode{
    private Follower follower;
    private PoseFactory poseFactory = PoseFactory.degrees();
    private Pose leaveAndParkStart = poseFactory.of(132.832, 59.8271, 90);
    private Pose leaveAndParkStart_2 = poseFactory.of(132.832, 59.8271, 180);
    private Pose leaveAndPark = poseFactory.of(127, 35, 180);
    private Pose leaveAndParkControl1 = poseFactory.of(88, 35, 180); // old control without second launch: (96, 50, 180);

    //For launch and park path
    //private final Pose start = poseFactory.of(84, 134, 90);
    private Pose launchAndParkStart_2 = poseFactory.of(84, 134, 270);
    private Pose moveForward = poseFactory.of(84, 114, 90);
    private Pose gardenIntakeEnd = poseFactory.of(126, 114, 90);
    private Pose gardenIntakeEnd2 = poseFactory.of(105, 103, 90);
    private Pose gardenIntakeEnd3 = poseFactory.of(126, 133, 0);
    private Pose backUpFromGarden = poseFactory.of(105, 134, 270);

    private Pose toSecondLaunchPos = poseFactory.of(120, 92, 0);
    private Pose toSecondLaunchPos1 = poseFactory.of(105, 25, 270);
    private Pose toSecondLaunchPos2 = poseFactory.of(85, 25, 90);
    private Pose inSecondLaunchPos = poseFactory.of(85, 7, 90);


    private final Pose gardenPoint1 = poseFactory.of(81.75, 116.75, 0);
    private final Pose gardenPoint2 = poseFactory.of(100.4483, 116.7474, 0);
    private final Pose gardenPoint3 = poseFactory.of(125.2332, 134.9275, 65);
    private final Pose gardenPoint4 = poseFactory.of(146, 132, 65);

    private final Pose flower1Point1 = poseFactory.of(81.7228, 120.75, 270);
    private final Pose flower1Point2 = poseFactory.of(117.2298, 120.75, 0);
    private final Pose flower1Point3 = poseFactory.of(117.4976, 92, 0);
    private final Pose flower1Point4 = poseFactory.of(130, 92, 0);



    private Pose launchAndPark = poseFactory.of(129, 45, 180);
    private Pose launchAndParkControl1 = poseFactory.of(125, 132, 0);

    private Pose hDLaunchandParkStart = poseFactory.of(80, 9, 90);
    private Pose hDLaunchandPark = poseFactory.of(127, 23, 180);
    private Pose hDLaunchandParkControl1 = poseFactory.of(75, 14, 0);
    boolean redAlliance;
    private Command decide;
    private Pose startPos;

    private double gateVoltage;

    private int gateTarget = -1;

    public enum AutoPath {
        HIVE_UP_PARK,
        HIVE_UP_SCORE,
        HIVE_DOWN_PARK,

    }

//    public Command startIntake = instant(() -> intakeMot.setPower(1.0) );
//    public Command stopIntake = instant(() -> intakeMot.setPower(0.0) );
    public Command aRleaveAndPark() {
        return sequential(
            follow(follower, launchAndPark())

        );
    }
    public Command aRlaunchAndPark() {
        return sequential(
                launchFourBalls(),
                runIntakeAtPower(1.0),
                runTransferAtPower(0.5),
//                follow(follower, flower1Intake()),
//                lowerFI(),
//                follow(follower, forwardIntoFlower1()),
//                wiggleFI(),
//                lowerFI(),
//                wiggleFI(),
//                lowerFI(),
//                wiggleFI(),
//                lowerFI(),
//                follow(follower, backUpFromFlower1()),
//                raiseFI(),
//                follow(follower, toSecondLaunchPos()),
//                launchFourBalls(),
                follow(follower, launchAndPark())
        );
    }

    public Command aRHDlaunchAndPark() {
        return sequential(
                waitMs(PARTNER_LAUNCH_TIME),
                launchFourBalls(),
                follow(follower, hDLaunchandPark())

        );
    }


    @Override
    public void runOpMode() throws InterruptedException {
        follower = Constants.create(hardwareMap);
        initializeHardware();


        //        follower.setPose(leaveAndParkStart_2);
//        follower.update();

//        Making follower to tell the robot
        TextMenu menu = new TextMenu();
        MenuInput menuInput = new MenuInput(MenuInput.InputType.CONTROLLER);
        menu.add(new MenuHeader("Auto Setup"))
                .add() //empty line
                .add("Pick alliance:")
                .add("alliancePicker", Alliance.class)
                .add()
                .add("pathPicker", AutoPath.class); // enum selector shortcut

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

        // prevents opmode from getting stuck in a loop if we accidentally don't do the text menu
        if (isStopRequested()) {
            return;
        }
//
        chosenAlliance = menu.getResult(Alliance.class, "alliancePicker");
        AutoPath chosenMovement = menu.getResult(AutoPath.class, "pathPicker");


        //double waitTime = menu.getResult(Double.class, "wait-slider-1");
        switch(chosenAlliance) {
            case RED:
                redAlliance = true;
                break;
            case BLUE:
                redAlliance = false;
                break;
            default:
                redAlliance = false;
                break;
        }

        switch(chosenMovement) {
            case HIVE_UP_PARK:
                decide = aRleaveAndPark();
                startPos = leaveAndParkStart_2;
                break;
            case HIVE_DOWN_PARK:
                decide = aRHDlaunchAndPark();
                startPos = hDLaunchandParkStart;
                break;
            case HIVE_UP_SCORE:
                decide = aRlaunchAndPark();
                startPos = launchAndParkStart_2;
                break;
            default:
                decide = aRleaveAndPark();
                break;
        }

//         this needs to be passed in via text menu so we can alternate between blue and red

        if(redAlliance) {
            poseFactory = PoseFactory.degrees().mirrorX(70.75).mirrorY(70.75);
            leaveAndParkStart_2 = poseFactory.of(132.832, 59.8271, 180);
            leaveAndPark = poseFactory.of(127, 32, 180);
            leaveAndParkControl1 = poseFactory.of(96, 50, 180);

            //For launch and park path
            //private final Pose start = poseFactory.of(84, 134, 90);
            launchAndParkStart_2 = poseFactory.of(84, 134, 270);
            launchAndPark = poseFactory.of(127, 32, 180);
            launchAndParkControl1 = poseFactory.of(125, 132, 0);

            hDLaunchandParkStart = poseFactory.of(80, 9, 90);
            hDLaunchandPark = poseFactory.of(127, 32, 180);
            hDLaunchandParkControl1 = poseFactory.of(75, 20, 0);
        } else {
            poseFactory = PoseFactory.degrees();
        }
        follower.setPose(startPos);
        Scheduler.reset();




        waitForStart();
        schedule(decide);

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            gateVoltage = gateServoFeedback.getVoltage();

            if (gateTarget != -1) {
                double error = GATE_VOLTS[gateTarget] - gateServoFeedback.getVoltage();
                double power = error * GATE_KP;

                if (Math.abs(error) < GATE_VOLT_TOLERANCE) {
                    gateTarget = -1; // Resets target when gate reaches position
                    gateServo.setPower(0);
                } else {
                    gateServo.setPower(power);
                }
            }

//            telemetry.addData("x", follower.pose().x());
//            telemetry.addData("y", follower.pose().y());
//            telemetry.addData("heading", follower.pose().heading());
//            telemetry.addData("gate servo voltage", gateServoFeedback.getVoltage());

            if (follower.currentPath() != null) {
//                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
//                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
        Pose finalPose = follower.pose();

        autoEndX = finalPose.x();
        autoEndY = finalPose.y();
        autoEndHeading = finalPose.heading();


    }


    public Path leaveAndPark() {
        return curve(leaveAndParkStart_2, leaveAndParkControl1, leaveAndPark).linear(leaveAndParkStart_2, leaveAndPark);
    }

    public Path launchAndPark() {
        return curve(launchAndParkStart_2, launchAndParkControl1, launchAndPark).linear(launchAndParkStart_2, launchAndPark);
    }

    public Path gardenIntake() {
        Path firstline = line(launchAndParkStart_2, gardenPoint1).constant(gardenPoint1).with(Constants.foresightConfig.maxPathSpeed.at(0.3));
        Path secondline = line(gardenPoint1, gardenPoint2).constant(gardenPoint2).with(Constants.foresightConfig.maxPathSpeed.at(0.3));
        Path thirdline = line(gardenPoint2, gardenPoint3).linear(gardenPoint2, gardenPoint3).with(Constants.foresightConfig.maxPathSpeed.at(0.3));
        Path fourthline = line(gardenPoint3, gardenPoint4).constant(gardenPoint4).with(Constants.foresightConfig.maxPathSpeed.at(0.3));
        telemetry.addLine("runnign gi");

//        Path secondLine = line(gardenIntakeEnd, gardenIntakeEnd2).linear(gardenIntakeEnd, gardenIntakeEnd2).with(Constants.foresightConfig.maxPathSpeed.at(0.3));
//        Path secondLine = line(gardenIntakeEnd, gardenIntakeEnd2).linear(gardenIntakeEnd, gardenIntakeEnd2).with(Constants.foresightConfig.maxPathSpeed.at(0.3));
//        Path thirdLine = line(gardenIntakeEnd2, gardenIntakeEnd3).linear(gardenIntakeEnd2, gardenIntakeEnd3).with(Constants.foresightConfig.maxPathSpeed.at(0.3));
//        Path thirdLine = line(gardenIntakeEnd2, gardenIntakeEnd3).linear(gardenIntakeEnd2, gardenIntakeEnd3).with(Constants.foresightConfig.maxPathSpeed.at(0.3));
        return path(firstline, secondline, thirdline, fourthline);

//        return line(launchAndParkStart_2, gardenIntakeEnd).constant(gardenIntakeEnd).with(Constants.foresightConfig.maxPathSpeed.at(0.1));
    }

    public Path flower1Intake() {
        Path firstline = line(launchAndParkStart_2, flower1Point1).constant(flower1Point1).with(Constants.foresightConfig.maxPathSpeed.at(1.0));
        Path secondline = line(flower1Point1, flower1Point2).constant(flower1Point2).with(Constants.foresightConfig.maxPathSpeed.at(1.0));
        Path thirdline = line(flower1Point2, flower1Point3).constant(flower1Point3).with(Constants.foresightConfig.maxPathSpeed.at(1.0));
        telemetry.addLine("runnign fi1");
        return path(firstline, secondline, thirdline);
    }
    public Path forwardIntoFlower1() {
        Path fourthline = line(flower1Point3, flower1Point4).constant(flower1Point4).with(Constants.foresightConfig.maxPathSpeed.at(0.7));
        return path(fourthline);
    }

    public Path backUpFromFlower1() {
        Path secondLine = line(flower1Point4, toSecondLaunchPos).constant(toSecondLaunchPos).with(Constants.foresightConfig.maxPathSpeed.at(0.5));
        return path(secondLine);
    }

    public Path toSecondLaunchPos() {
//        Path firstLine = line(flower1Point4, flower1Point4).linear(gardenIntakeEnd2, backUpFromGarden).with(Constants.foresightConfig.maxPathSpeed.at(0.5));
//        Path secondLine = line(flower1Point4, toSecondLaunchPos).tangent().with(Constants.foresightConfig.maxPathSpeed.at(0.5));
        Path secondLine2 = line(toSecondLaunchPos, toSecondLaunchPos1).tangent().with(Constants.foresightConfig.maxPathSpeed.at(0.5));
        Path thirdLine = line(toSecondLaunchPos1, toSecondLaunchPos2).tangent().with(Constants.foresightConfig.maxPathSpeed.at(0.5));
        Path fourthLine = line(toSecondLaunchPos2, inSecondLaunchPos).constant(inSecondLaunchPos).with(Constants.foresightConfig.maxPathSpeed.at(0.5));
        return path(secondLine2, thirdLine, fourthLine);
    }

    public Path gardenToLaunch() {
        return line(gardenIntakeEnd, launchAndParkStart_2).constant(270);
    }


    public Path hDLaunchandPark() {
        return curve(hDLaunchandParkStart, hDLaunchandParkControl1, hDLaunchandPark).linear(hDLaunchandParkStart, hDLaunchandPark);
    }

    // Mechanism movement commands (intake and launching)
    public Command runIntakeAtPower(double intakePower) {
        return sequential(
                // Set intake to power requested
                instant(() -> intakeMot.setPower(intakePower))
                );
    }

    public Command runTransferAtPower(double transferPower) {
        return sequential(
                // Set intake to power requested
                instant(() -> transferWheelMot.setPower(transferPower))
                );
    }

    public Command lowerFI() {
        return sequential(
                instant(() -> leftFIServo.setPosition(FLOWER_INTAKE_POS_DOWN)),
                instant(() -> rightFIServo.setPosition(FLOWER_INTAKE_POS_DOWN)),
                instant(() -> intakeMot.setPower(1.0)),
                instant(() -> transferWheelMot.setVelocity(TRANSFER_SPEED)),

                waitMs(500)

        );
    }

    public Command raiseFI() {
        return sequential(
                instant(() -> leftFIServo.setPosition(FLOWER_INTAKE_POS_UP)),
                instant(() -> rightFIServo.setPosition(FLOWER_INTAKE_POS_UP)),
                instant(() -> intakeMot.setPower(0.0)),
                instant(() -> transferWheelMot.setVelocity(0.0)),

                waitMs(500)

        );
    }

    public Command wiggleFI() {
        return sequential(
                instant(() -> leftFIServo.setPosition(FLOWER_INTAKE_POS_WIGGLE)),
                instant(() -> rightFIServo.setPosition(FLOWER_INTAKE_POS_WIGGLE)),

                waitMs(500)

        );
    }
    public Command leaveFromWall() {
        return sequential(
                // Turn on intake
                instant(() -> FRMotor.setPower(0.4)),
                instant(() -> BRMotor.setPower(0.4)),
                instant(() -> FLMotor.setPower(0.4)),
                instant(() -> BLMotor.setPower(0.4)),


                // Run intake for the time in seconds
                waitMs(1000),
                instant(() -> FRMotor.setPower(0.4)),
                instant(() -> BRMotor.setPower(-0.4)),
                instant(() -> FLMotor.setPower(-0.4)),
                instant(() -> BLMotor.setPower(0.4)),
                waitMs(1000),
                instant(() -> FRMotor.setPower(-0.4)),
                instant(() -> BRMotor.setPower(-0.4)),
                instant(() -> FLMotor.setPower(-0.4)),
                instant(() -> BLMotor.setPower(-0.4)),
                waitMs(1200),
                // Turn intake off
                instant(() -> FRMotor.setPower(0.0)),
                instant(() -> BRMotor.setPower(0.0)),
                instant(() -> FLMotor.setPower(0.0)),
                instant(() -> BLMotor.setPower(0.0))
        );
    }

    public Command launchFourBalls() {
        return sequential(
                // Turn on transfer wheel
                instant(() -> lowerFlywheelMot.setVelocity(LOWER_LAUNCHER_SPEED_FAR)),
                instant(() -> upperFlywheelMot.setVelocity(UPPER_LAUNCHER_SPEED_FAR)),
                waitMs(BALLS_TO_LAUNCH_TIME),
                instant(() -> transferWheelMot.setVelocity(TRANSFER_SPEED)),

                // Wait for balls to get to launcher
                waitMs(500), //TODO: need to decide a constant value

                instant(() -> gateServo.setPower(0.5)),
                waitMs(300),
                instant(() -> gateServo.setPower(0)),


                // Wait for four balls to launch7
                waitMs(3000),
                //TODO: need a constant for this too to tune later

                // Turn launcher off
                instant(() -> transferWheelMot.setPower(0.0)),
                instant(() -> lowerFlywheelMot.setPower(0.0)),
                instant(() -> upperFlywheelMot.setPower(0.0)),
                instant(() -> gateServo.setPower(-0.5)),
                waitMs(300),
                instant(() -> gateServo.setPower(0))
//                instant(() -> gateServo.setPower(0.0)),
//                instant(() -> gateTarget = 0)
        );
  }

    public Command driveForwardForTime(int timeMs, double power) {
        telemetry.addLine("driving forward for time");
        return sequential(
                instant(() -> {
                    FRMotor.setPower(power);
                    BRMotor.setPower(power);
                    FLMotor.setPower(power);
                    BLMotor.setPower(power);
                }),

                waitMs(timeMs),

                instant(() -> {
                    FRMotor.setPower(0);
                    BRMotor.setPower(0);
                    FLMotor.setPower(0);
                    BLMotor.setPower(0);
                })
        );
    }



}