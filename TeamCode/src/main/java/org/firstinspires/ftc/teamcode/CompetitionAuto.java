package org.firstinspires.ftc.teamcode;

import com.loonybot.sidekick.Sk;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;


import static com.pedropathing.ivy.Scheduler.isScheduled;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.repeat;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.menu.MenuFinishedButton;
import org.firstinspires.ftc.teamcode.menu.MenuHeader;
import org.firstinspires.ftc.teamcode.menu.MenuInput;
import org.firstinspires.ftc.teamcode.menu.MenuSlider;
import org.firstinspires.ftc.teamcode.menu.TextMenu;
//67
import static com.pedropathing.ivy.groups.Groups.parallel;
@Autonomous(name = "417 Auto")
public class CompetitionAuto extends BaseOpMode {
    //when you select the class
    //the values of the paths
    private PoseFactory poseFactory = PoseFactory.degrees();
    private Pose[] points = new Pose[32]; //this holds the poses for any path
    private Pose autoParkingStartPose;
    private Pose shootPose; //small move forward before the first garden shot
    private boolean hiveTipped;
    private Command gardenPartOne;
    private boolean gardenPartTwoStarted = false;

    private final ElapsedTime timer = new ElapsedTime();

    public enum AutoPath { //different options for auto routine
        GARDEN_PATH,
        FLOWER_PATH,
        PARKING_PATH,
        SHOOT_PATH
    }

    private double parkingBias = 0;
    public double waitTimeMs; //how long we wait at the start
    //what happens when you press the start button on the driver hub

    //create paths for GARDEN_PATH, telling the paths to go in order, intaking and shooting

    @Override
    public void runOpMode() throws InterruptedException {
        //initialize hardware
        initializeHardware();
        //Making follower to tell the robot
        TextMenu menu = new TextMenu();
        MenuInput menuInput = new MenuInput(MenuInput.InputType.CONTROLLER);
        menu.add(new MenuHeader("Auto Setup"))
                .add() //empty line
                .add("Pick alliance:")
                .add("alliancePicker", Alliance.class)
                .add()
                .add("Pick a path:")
                .add("pathPicker", AutoPath.class) // enum selector shortcut
                .add()
                .add("Wait time:")
                .add("waitSlider", new MenuSlider(0.0, 30.0))
                .add()
                .add("Distance from far wall to park")
                .add("parkingBias", new MenuSlider(-15, 15))
                .add()
                .add("More (Debug) or Less (Comp) telemetry scans")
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
        if (isStopRequested()) {
            return;
        }


        // get data from menu
        chosenAlliance = menu.getResult(Alliance.class, "alliancePicker");
        PoseStorage.chosenAlliance = menu.getResult(Alliance.class, "alliancePicker");
        AutoPath chosenPath = menu.getResult(AutoPath.class, "pathPicker");
        waitTimeMs = menu.getResult(Double.class, "waitSlider") * 1000.0;
        speed = menu.getResult(SpeedMode.class, "OperatingMode");
        if (speed.equals(SpeedMode.COMP)) {
            telemetryPeriod = 25;
        } else {
            telemetryPeriod = 15;
        }
        // set up the poseFactory and poses
        if (chosenAlliance.equals(Alliance.RED)) {
            poseFactory = poseFactory.mirrorY(70.75);
            poseFactory = poseFactory.mirrorX(70.75);
        }
        autoParkingStartPose = poseFactory.of(126.2764, 9.6619, 90);

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        //this changes based on path

        switch (chosenPath) {
            case GARDEN_PATH:
                initializeGardenPath(points, poseFactory);
                follower.setPose(points[0]);
                gardenPartOne = autoRoutineGardenPartOne();
                schedule(gardenPartOne);
                break;
            case FLOWER_PATH:
                initializeFlowerPath(points, poseFactory);
                follower.setPose(points[0]);
                schedule(autoRoutineFlower());
                break;
            case PARKING_PATH:
                follower.setPose(autoParkingStartPose);
                schedule(autoParkingPath());
                break;
            case SHOOT_PATH:
                initializeShootPath(points, poseFactory);
                follower.setPose(points[0]);
                schedule(autoRoutineShoot());
                break;
            default:
                schedule(autoParkingPath());
                telemetry.addLine("How did you do this? You have to choose a path!");
        }
        follower.update();
        waitForStart();


        while (opModeIsActive()) {
            Scheduler.execute();
            turret.updateLauncherPidf();
            follower.update();
            if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
                Sk.note("Pinpoint is crazy");
                telemetry.addLine("Pinpoint is crazy");
                follower.stop();
            }
            if (loops % telemetryPeriod == 0) {

                printTelemetry();

                if (follower.currentPath() != null) {
                    telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                    telemetry.addData("Path number", follower.pathIndex());
                }

                telemetry.update();
            }
            if (chosenPath == AutoPath.GARDEN_PATH && !gardenPartTwoStarted && !Scheduler.isScheduled(gardenPartOne)) {
                //TODO
                //hiveTipped = !IS_HIVE_SCORABLE();
                schedule(autoRoutineGardenPartTwo(hiveTipped));
                gardenPartTwoStarted = true;
            }

        }
        PoseStorage.endPose = follower.pose();
    }

    public Command intakeBallForMillis(long millis) {
        return Command.build()
                .setStart(() -> {
                    //something goes here
                    timer.reset();
                    intakeMotor.setPower(INTAKE_SPEED);
                })
                .setDone(() ->
                        timer.milliseconds() > millis)
                .setEnd(endCondition -> {
                    intakeMotor.setPower(0.0);
                    // executed on end
                })
                .requiring(intakeMotor);
    }

    //    public Command rampUp() {
//        return instant(() -> { if (flowerRamp != null) flowerRamp.setPosition(RAMP_UP); });
//    }
//    public Command rampDown() {
//        return instant(() -> { if (flowerRamp != null) flowerRamp.setPosition(RAMP_DOWN); });
//    }
    public Command startUp() {
        return sequential(instant(() -> turret.setVelocity(turret.VELOCITY_1, turret.VELOCITY_2)),
                instant(() -> turret.turnRelative(.4096)));
    }

    public Command shootBalls(int numBalls, double angle) {
        return sequential(
                instant(() -> turret.turnRelative(angle)),
                instant(() -> turret.setVelocity(turret.VELOCITY_1, turret.VELOCITY_2)),
                waitMs(3000), // tune this
                //was 700
                instant(() -> gate.setPosition(GATE_OPEN)),
                //instant(() -> intakeOn()),

                instant(() -> intakeAndTransfer(true)),
                waitMs(750),
                instant(() -> intakeAndTransfer(false)),//longer wait time for launch
                instant(() -> gate.setPosition(GATE_CLOSED)),
                instant(() -> turret.setVelocity(0, 0))
        );
    }

    public Command shootBalls(int numBalls) {
        return shootBalls(numBalls, 0);
    }

    public Command spinupLaunch() {
        return sequential(
                instant(() -> turret.turnRelative(turret.servoPosToAngle(.409))),
                instant(() -> flowerRamp.setPosition(RAMP_UP)),
                instant(() -> turret.setVelocity(turret.VELOCITY_1, turret.VELOCITY_2)));
    }

    public Command intake(long millis) {
        return Command.build()
                .setStart(() -> {
                    timer.reset();
                    intakeMotor.setPower(INTAKE_SPEED);
                })
                .setDone(() -> timer.milliseconds() >= millis)
                .setEnd(endCondition ->
                {
                    intakeMotor.setPower(0);
                })
                .requiring(intakeMotor);
    }
    public Command faceTurretBackward() {
        return instant(() ->
                turret.servoPosition(1)
        );
    }
    public Command faceTurretForward() {
        return instant(() ->
                turret.servoPosition(.4096)
        );
    }
    public Command flowerIntakeDown() {
        return instant(()-> {
            flowerRamp.setPosition(0.33);
        });
    }
    public Command flowerIntakeUp() {
        return instant(()-> {
            flowerRamp.setPosition(0.72);
        });
    }
    public Command followTimeout(Follower follower, Path path) {
        return followTimeout(follower, path, getReasonableTime(path));
    }
    public CommandBuilder followTimeout(Follower follower, Path path, double millis) {
        return new CommandBuilder()
                .setStart(() -> {
                    double timeStill;
                    Pose previous;
                    double lastTimeMoved;
                    ElapsedTime timer = new ElapsedTime();
                    timer.reset();
                    follower.follow(path);
                })
                .setExecute(()-> {

                })
                .setDone(()-> follower.atParametricEnd()|| timer.milliseconds() > millis);
    }
    public double getReasonableTime(Path path) {
        double millis = (path.curve.length())/
                (Math.min((Constants.foresightConfig.maxAchievableStrafeVelocity.get()), Constants.foresightConfig.maxAchievableForwardVelocity.get()))
                * 1300 + 1000;
        return millis;
    }
    public int getRightAngle(double angle, double inWallNormal) {
        double relativeAngle = angle - inWallNormal;
        if (relativeAngle < 0) {
            relativeAngle += 360;
        }
        if (relativeAngle > 360) {
            relativeAngle -= 360;
        }

        for (int i = 0; i < 4; i++) {
            if (Math.abs(90*i - relativeAngle) < 15) {
                return i;
            }
        }
        return -1;
    }
    public double getRobotAxis(int rightAngle, boolean rampDown) {
        if (rightAngle == 0) {
            return rampDown? 15:10;
        } else {
            return 7.25;
        }
    }
    public double getRobotAxis(int rightAngle) {
        return getRobotAxis(rightAngle, false);
    }


    public Command intakeOn() {
        return instant(() -> {
            intakeMotor.setPower(INTAKE_SPEED);
        }).requiring(intakeMotor);
    }

    public Command intakeOff() {
        return instant(() -> {
            intakeMotor.setPower(0);
            transferMotor.setPower(0);
        }).requiring(intakeMotor);
    }
    public Command moveForward(double millis) {
        return infinite(() -> follower.manual(0.3, 0, 0)).raceWith(waitMs(millis)).requiring(follower);
    }
    //    public Command determineTip(double) {
//        return conditional(decider -> (hiveIsScorable))
//    }
    public Command autoRoutineGardenPartOne() {
        return sequential(
                waitMs(waitTimeMs),
                follow(follower, Paths.line(points[0], shootPose).constant(shootPose)),

                shootBalls(4,180),

                parallel(follow(follower, Paths.line(shootPose, points[1]).constant(points[1]))
                ),

                // drive into the balls with intake running
                intakeOn(),
                follow(follower, Paths.line(points[1], points[2]).constant(points[2])),
                //moveForward(700),
                intakeOn(),

                waitMs(700), // time to pick up balls, tune this
                follow(follower, Paths.line(points[2], points[1]).constant(points[2])),

                follow(follower, Paths.line(points[1], points[2]).constant(points[2])),
                //moveForward(700),
                intakeOn(),
                waitMs(700),
                follow(follower, Paths.line(points[2], points[3]).constant(points[3])),
                intakeOff()

                //follow(follower, Paths.line(points[3], shootPose).constant(shootPose)),
        );
    }
    public Command autoRoutineGardenPartTwo(boolean hiveTipped) {
        if (hiveTipped) {
            return sequential(
                    follow(follower, Paths.line(points[3], points[4]).constant(points[4])),
                    follow(follower, Paths.line(points[4], points[5]).constant(points[5])),
                    follow(follower, Paths.line(points[5], points[6]).constant(points[6])),
                    shootBalls(4),
                    follow(follower, Paths.line(points[6], points[7]).constant(points[7])),
                    follow(follower, Paths.line(points[7], points[8]).constant(points[8]))
            );
        } else {
            return sequential(
                    follow(follower, Paths.line(points[3], shootPose).constant(shootPose)),
                    shootBalls(4),
                    follow(follower, Paths.line(shootPose, points[3]).constant(points[3])),
                    follow(follower, Paths.line(points[3], points[8]).constant(points[8]))
            );
        }
    }
    public void initializeGardenPath(Pose[] gardenPoses, PoseFactory poseFactory) { //BRUTE FORCE MIRROR
        gardenPoses[0] = poseFactory.of(84.1293, 132.8942, 90);
        if (chosenAlliance.equals(Alliance.RED)) {
            gardenPoses[1] = poseFactory.of(119.598, 92.8211, 180); //this one
            gardenPoses[2] = poseFactory.of(127, 93.4615, 180); // this one
            gardenPoses[3] = poseFactory.of(119.9248, 91.6962, 180);
        } else {
            gardenPoses[1] = poseFactory.of(119.598, 92.8211, 0); //this one
            gardenPoses[2] = poseFactory.of(127, 93.4615, 0); // this one
            gardenPoses[3] = poseFactory.of(119.9248, 91.6962, 0);
        }
        gardenPoses[4] = poseFactory.of(105.4226, 30.1768, -90);
        gardenPoses[5] = poseFactory.of(76.4427, 26.1793, -90);
        gardenPoses[6] = poseFactory.of(83.7372, 8.6485, -90);
        gardenPoses[7] = poseFactory.of(83.3717, 29.9152, -90);
        gardenPoses[8] = poseFactory.of(129.5481, 36 + parkingBias, -90);

        // slightly forward from the start pose, flip the sign on y if it moves the wrong way
        shootPose = poseFactory.of(84.1293, 120, 90);
    }
    public Command autoParkingPath() {
        Pose end = poseFactory.of(126.76431357656855, 24, 90);
        return sequential(
                waitMs(waitTimeMs),
                follow(follower,
                        Paths.line(autoParkingStartPose, end).constant(end))
        );

    }
    public Command autoRoutineFlower() {
        return sequential(
                flowerIntakeDown(),
                waitMs(waitTimeMs),
                faceBackward(),
                follow(follower,Paths.line(points[0], shootPose).constant(points[1])),
                shootBalls(4, 180),
                follow(follower,Paths.line(shootPose, points[1]).constant(points[1])),


                follow(follower,Paths.line(points[1], points[2]).constant(points[2])),
                intakeOn(),
                follow(follower, Paths.line(points[2], points[3]).constant(points[3])),
                intakeOn(),
                follow(follower, Paths.line(points[3], points[4]).constant(points[4])),
                intakeOff(),
                follow(follower, Paths.line(points[4], points[5]).constant(points[5])),
                flowerIntakeUp(),
                //shootBalls(4, 180).raceWith(hold(follower)),
                follow(follower, Paths.line(points[5], points[6]).constant(points[6]))
        );
    }
    public Command faceBackward(){
        return instant(()-> turret.faceBackward());
    }
    public void initializeFlowerPath(Pose[] flowerPoses, PoseFactory poseFactory) {
        flowerPoses[0] = poseFactory.of(79, 7, -90);
        flowerPoses[1] = poseFactory.of(84.7, 24, -90);
        flowerPoses[2] = poseFactory.of(94.4916, 22, -90);
        flowerPoses[3] = poseFactory.of(94.0503, 14, -90);
        flowerPoses[4] = poseFactory.of(94.4916, 22, -90);
        flowerPoses[5] = poseFactory.of(84.7, 24, -90);
        flowerPoses[6] = poseFactory.of(129.3126, 36 + parkingBias, -90);
        shootPose = poseFactory.of(79.1085, 24, -90);//always face the back
    }
    public void initializeShootPath(Pose[] shootPoses, PoseFactory poseFactory) {
        shootPoses[0] = poseFactory.of(55, 8, 90);           // start
        shootPoses[1] = poseFactory.of(55, 24, 90);               // path1
        shootPoses[2] = poseFactory.of(29, 13, 0);   // point2
        shootPoses[3] = poseFactory.of(14, 8, 0);
        // point3
        shootPoses[4] = poseFactory.of(56.0542, 120, 50);
        // point4
        shootPoses[8] = poseFactory.of(20.2091, 80.9294, 0);
        shootPoses[9] = poseFactory.of(22.1937, 110.1101, 0);
//        point4Segment1Start = poseFactory.of(56.0542, 128.0638, 0);
//        point4Segment1End = poseFactory.of(56.0542, 128.0638, 0);

        // point4Control1
        shootPoses[6] = poseFactory.of(55, 117, -90);      // point5 (Launch point)
        shootPoses[10] = poseFactory.of(48, 120, 90);      //flower point
        shootPoses[11] = poseFactory.of(48, 125, 90);
        shootPoses[12] = poseFactory.of(48,117,90);
        shootPoses[14] = poseFactory.of(61.26,69.95,90);       // Point for going under the Hive

        shootPoses[7] = poseFactory.of(15.1157, 95.9429, -152.6605); // point6

    }
    public Command autoRoutineShootWithHiveScorableCheck() {
        Command firstPart = sequential(
                spinupLaunch(),
                waitMs(1500),
                follow(follower, Paths.line(points[0], points[1]).constant(points[1])),
                shootBalls(4),
                follow(follower, Paths.line(points[1], points[2]).tangent()),

                intakeOn(),

                follow(follower, Paths.line(points[2], points[3])
                                .constant(points[3])
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.25)) //decides how much % of max speed
                ),
                follow(follower, Paths.line(points[3], points[2]).constant(points[2])),
                follow(follower, Paths.line(points[2], points[1]).constant(points[1]))

        );
        // secondPartHiveStillScorable is for when IS_HIVE_SCORABLE is true and secondPartHiveNotScorable is for when IS_HIVE_SCORABLE is false
        Command secondPartHiveStillScorable = sequential(
                intakeOff(),
                shootBalls(4),
                follow(follower, Paths.line(points[1], points[14]).constant(points[14])),
                follow(follower, Paths.line(points[14], points[6]).constant(90)),
                follow(follower, Paths.line(points[6], points[10]).constant(points[10]))
        );
        Command secondPartHiveNotScorable = sequential(
                follow(follower, Paths.line(points[1], points[14]).constant(points[14])),
                follow(follower, Paths.line(points[14], points[6]).constant(points[6])),
                intakeOff(),
                shootBalls(4),
                follow(follower, Paths.line(points[6], points[10]).constant(points[10]))
                );
        Command parkAtEnd = sequential(
                flowerIntakeDown(),
                waitMs(500),
                intakeOn(),
                follow(follower, Paths.line(points[10], points[11]).constant(points[11])),
                waitMs(1000),
                follow(follower, Paths.line(points[11], points[12]).constant(points[12])),
                flowerIntakeUp(),
                follow(follower, Paths.line(points[12], points[6]).constant(points[6])),  //go back to launch
                intakeOff(),
                shootBalls(4),


                follow(follower, Paths.line(points[6], points[7]).constant(points[7])) //park

        );

        return sequential(
                firstPart,
                conditional(
                        () -> IS_HIVE_SCORABLE(),  // Checks if Hive is scorable
                        secondPartHiveStillScorable, // if IS_HIVE_SCORABLE returns true
                        secondPartHiveNotScorable    // if IS_HIVE_SCORABLE returns false
                ),
                parkAtEnd
        );
    }

    public Command autoRoutineShoot() {

        return sequential(
                spinupLaunch(),
                waitMs(1500),
                follow(follower, Paths.line(points[0], points[1]).constant(points[1])),
                shootBalls(4),
                follow(follower, Paths.line(points[1], points[2]).tangent()),


                intakeOn(),

                follow(follower, Paths.line(points[2], points[3])
                                .constant(points[3])
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.25))
                        //50% of max speed
                ),

                follow(follower, Paths.curve(points[3], points[8], points[9], points[4]).tangent().with(Constants.foresightConfig.maxPathSpeed.at(1.0))
                ),


                follow(follower, Paths.line(points[4], points[6]).constant(points[6]).with(Constants.foresightConfig.maxPathSpeed.at(1.0))), //curve to shoot pose on scoretable side

                intakeOff(),
                shootBalls(4),
                //follow(follower, Paths.line(points[6], points[10]).constant(points[10])), //setup for flower



                //flowerIntakeDown(),
                //waitMs(500),
                //intakeOn(),
//                follow(follower, Paths.line(points[10], points[11]).constant(points[11])), //intake from flower
//                waitMs(1000),
//                follow(follower, Paths.line(points[11], points[12]).constant(points[12])),
//
//                follow(follower, Paths.line(points[12], points[6]).constant(points[6])),//go back to launch
////                intakeOff(),
////                flowerIntakeUp(),
//
//                shootBalls(4),


                follow(follower, Paths.line(points[6], points[7]).constant(points[7])) //park

        );
    }
}