package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.ProgrammingBoards.Ramp;

//only moves the ramp, for finding the up and down positions
//gamepad 1 right bumper switches between up and down, starts up
//edit the positions live in the dashboard under Ramp
@TeleOp(name = "RampTest")
public class RampTest extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        //sends telemetry to both driver station and ftc dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Ramp ramp = new Ramp(hardwareMap);
        ramp.raise(); //goes up at init
        boolean down = false;
        boolean lastBumper = false;

        waitForStart();

        while (opModeIsActive()) {
            //one switch per press
            if (gamepad1.right_bumper && !lastBumper) {
                down = !down;
            }
            lastBumper = gamepad1.right_bumper;

            if (down) {
                ramp.drop();
            } else {
                ramp.raise();
            }

            telemetry.addData("ramp", down ? "down" : "up");
            telemetry.addData("ramp position", ramp.ramp.getPosition());
            telemetry.addData("up position", Ramp.upPosition);
            telemetry.addData("down position", Ramp.downPosition);
            telemetry.update();
        }
    }
}
