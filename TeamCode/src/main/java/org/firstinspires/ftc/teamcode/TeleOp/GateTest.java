package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.ProgrammingBoards.Gate;

//only moves the gate, for finding the open and closed positions
//hold right bumper to open, let go to close
//edit the positions live in the dashboard under Gate
@TeleOp(name = "GateTest")
public class GateTest extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        //sends telemetry to both driver station and ftc dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Gate gate = new Gate(hardwareMap); //starts closed

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.right_bumper) {
                gate.open();
            } else {
                gate.close();
            }

            telemetry.addData("gate open", gate.isOpen());
            telemetry.addData("gate position", gate.gate.getPosition());
            telemetry.addData("open position", Gate.openPosition);
            telemetry.addData("closed position", Gate.closedPosition);
            telemetry.update();
        }
    }
}
