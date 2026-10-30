package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class TurboButton extends OpMode {
    @Override
    public void init() {

    }
    @Override
    public void loop() {
      double  speedMultiplier;
        if(gamepad1.a) {
            speedMultiplier= 2;
            double rightstickY = -gamepad1.right_stick_y;
            double leftstickY = -gamepad1.left_stick_y;
            double ForwardspeedRight = rightstickY * speedMultiplier;

            double ForwardspeedLeft = leftstickY * speedMultiplier;
            telemetry.addData("ForwardSpeedRight", ForwardspeedRight);
            telemetry.addData("ForwardSpeedLeft", ForwardspeedLeft);


        }
        else {
            speedMultiplier= 0.5;
            double rightstickY = -gamepad1.right_stick_y;
            double leftstickY = -gamepad1.left_stick_y;
            double ForwardspeedRight = rightstickY * speedMultiplier;

            double ForwardspeedLeft = leftstickY * speedMultiplier;
            telemetry.addData("ForwardSpeedRight", ForwardspeedRight);
            telemetry.addData("ForwardSpeedLeft", ForwardspeedLeft);

        }

    }


}
