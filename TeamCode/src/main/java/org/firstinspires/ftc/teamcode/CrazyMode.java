package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class CrazyMode extends OpMode {
    @Override
    public void init() {

    }

    @Override
    public void loop() {
        if(gamepad1.a)
        {
            double rightstickX = -gamepad1.right_stick_y;
            double leftstickX = -gamepad1.left_stick_y;
            double rightstickY = gamepad1.right_stick_x;
            double leftstickY = gamepad1.left_stick_x;
            telemetry.addData("RightStickX", rightstickX);
            telemetry.addData("LeftStickX", leftstickX);
            telemetry.addData("RightStickY", rightstickY);
            telemetry.addData("LeftStickY", leftstickY);



        }
        else {
            double rightstickX = gamepad1.right_stick_x;
            double leftstickX = gamepad1.left_stick_x;
            double rightstickY = -gamepad1.right_stick_y;
            double leftstickY = -gamepad1.left_stick_y;
            telemetry.addData("RightStickX", rightstickX);
            telemetry.addData("LeftStickX", leftstickX);
            telemetry.addData("RightStickY", rightstickY);
            telemetry.addData("LeftStickY", leftstickY);
        }
    }
}

