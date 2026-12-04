package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name="Test Limelight")
public class LimelightTest extends BaseOpMode {
    @Override
    public void initializeHardware() {
        super.initializeHardware();
    }

    @Override
    public void runOpMode() throws InterruptedException {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        waitForStart();
        double forward;
        double lateral;
        double turn;
        LLResult pic;
        chosenAlliance = Alliance.BLUE;
        follower.setPose(PoseStorage.endPose);
        while (opModeIsActive()) {
            if (gamepad1.left_bumper) {
                follower.setPose(new Pose(8.5, 144-8.5, Math.toRadians(-90)));
            }
            if (gamepad1.right_bumper) {
                follower.setPose(new Pose(8.5, 8.5, Math.toRadians(90)));
            }
            forward = -gamepad1.left_stick_y;
            lateral = -gamepad1.left_stick_x;
            turn = -gamepad1.right_stick_x;
            follower.manual(forward, lateral, turn);
            pic = limelight.getLatestResult();

            Pose pose = votePose(pic);
            telemetry.addData("Alleged x", pose.x() );
            telemetry.addData("Alleged y", pose.y() );
            telemetry.update();
        }
    }
}