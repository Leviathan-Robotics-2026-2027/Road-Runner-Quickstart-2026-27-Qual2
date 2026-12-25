package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.ProgrammingBoards.Gate;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Intake;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Transfer;

//left bumper runs intake and transfer, intake can only stop after the transfer has
//right bumper opens the gate, waits, then runs both and ignores the color sensors
//gate is closed unless right bumper is held
//transfer stops if it struggles, let go of the bumper to reset
//square outtakes both at full speed
@TeleOp(name = "IntakeTest")
public class IntakeTest extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        //sends telemetry to both driver station and ftc dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);
        Gate gate = new Gate(hardwareMap); //starts closed

        waitForStart();

        while (opModeIsActive()) {
            //only open while shooting, square wins over right bumper
            if (gamepad1.right_bumper && !gamepad1.square) {
                gate.open();
            } else {
                gate.close();
            }

            if (gamepad1.square) {
                //outtakes both at full speed, ignores the color sensors
                intake.intake.setPower(-1);
                transfer.transfer.setPower(-1);
            } else if (gamepad1.right_bumper && !gate.isReady()) {
                //gate is still opening
                intake.runIntake(0);
                transfer.runTransfer(0);
            } else if (gamepad1.right_bumper) {
                //ignores the color sensors
                intake.runIntakeNoSensor(Intake.intakeSpeed);
                transfer.runTransferNoSensor(Transfer.shootSpeed); //still stops if it struggles
            } else if (gamepad1.left_bumper) {
                //transfer stops first, from struggling or cs2
                transfer.runTransfer(1);
                boolean transferStopped = transfer.isStalled()
                        || (Transfer.useColorSensor && transfer.isStopped());
                //intake only listens to cs1 once the transfer has stopped
                if (transferStopped) {
                    intake.runIntake(1);
                } else {
                    intake.runIntakeNoSensor(Intake.intakeSpeed);
                }
            } else {
                intake.runIntake(0);
                transfer.runTransfer(0);
            }

            telemetry.addData("gate open", gate.isOpen());
            telemetry.addData("intake stopped", intake.isStopped());
            telemetry.addData("transfer stopped", transfer.isStopped());
            telemetry.addData("transfer struggling stop", transfer.isStalled());
            telemetry.addData("transfer velocity", transfer.transfer.getVelocity());
            telemetry.addData("transfer fluctuation", transfer.getFluctuation());
            telemetry.addData("cs1 hue", intake.getHue());
            telemetry.addData("cs1 sat", intake.getSaturation());
            telemetry.addData("cs1 bright", intake.getBrightness());
            telemetry.addData("cs2 hue", transfer.getHue());
            telemetry.addData("cs2 sat", transfer.getSaturation());
            telemetry.addData("cs2 bright", transfer.getBrightness());
            telemetry.update();
        }
    }
}
