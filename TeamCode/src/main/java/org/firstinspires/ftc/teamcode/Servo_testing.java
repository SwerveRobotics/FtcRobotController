package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Servo Tester")
public class Servo_testing extends BaseOpMode {

    private double position = 0.5;

    public void runOpMode() throws InterruptedException {
        initializeHardware();


        waitForStart();

        while (opModeIsActive()) {

            double joystick = -gamepad1.right_stick_y;

            if (Math.abs(joystick) > 0.05) {
                position += joystick * 0.05/100;
            }

            position = Math.max(0.0, Math.min(1.0, position));

            turretServo.setPosition(position);
            turretServo2.setPosition(position);

            telemetry.addData("Servo 1", turretServo.getPosition());
            telemetry.addData("Servo 2", turretServo2.getPosition());
            telemetry.addLine();
            telemetry.addData("Encoder Voltage", servoEncoder.getVoltage());
            telemetry.addData("Position", position);
            telemetry.update();
        }
    }
}