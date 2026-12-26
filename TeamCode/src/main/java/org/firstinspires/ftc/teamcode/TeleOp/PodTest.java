package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

//shows every encoder port, nothing moves
//spin one pod by hand and see which name counts
@TeleOp(name = "PodTest")
public class PodTest extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        //sends telemetry to both driver station and ftc dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        String[] names = {"leftFront", "leftBack", "rightFront", "rightBack", "intake", "transfer", "flywheel", "turret"};
        DcMotorEx[] motors = new DcMotorEx[names.length];
        int[] start = new int[names.length];
        for (int i = 0; i < names.length; i++) {
            motors[i] = hardwareMap.get(DcMotorEx.class, names[i]);
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); //easy to push
            start[i] = motors[i].getCurrentPosition();
        }

        //works in init too
        while (!isStopRequested()) {
            for (int i = 0; i < names.length; i++) {
                telemetry.addData(names[i] + " (port " + motors[i].getPortNumber() + ")",
                        motors[i].getCurrentPosition() - start[i]);
            }
            telemetry.update();
        }
    }
}
