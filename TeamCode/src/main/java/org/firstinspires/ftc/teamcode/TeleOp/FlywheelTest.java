package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.ProgrammingBoards.Flywheel;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Gate;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Intake;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Transfer;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Turret;

//flywheel, intake and transfer run, for tuning the flywheel pidf
//left bumper runs intake and transfer with the color sensors
//right bumper opens the gate, waits, then runs both and ignores the color sensors
//gate is closed unless right bumper is held
//square outtakes both at full speed
//dpad up and down change both transfer speeds
//turret isn't powered, turn it by hand to test the lower speed and p when facing back
@Config
@TeleOp(name = "FlywheelTest")
public class FlywheelTest extends LinearOpMode {
    //edit live in the dashboard config tab, flywheel pidf is under Flywheel
    public static double transferStep = 0.05; //dpad up and down change both transfer speeds by this

    @Override
    public void runOpMode() throws InterruptedException {

        //sends telemetry to both driver station and ftc dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Flywheel flywheel = new Flywheel(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);
        Gate gate = new Gate(hardwareMap); //starts closed
        Turret turret = new Turret(hardwareMap); //only read, never powered
        turret.resetAngle(); //turret must face robot forward at init
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        double startTransferSpeed = Transfer.transferSpeed;
        double startShootSpeed = Transfer.shootSpeed;
        double transferChange = 0;
        boolean lastDpadUp = false;
        boolean lastDpadDown = false;

        ElapsedTime loopTimer = new ElapsedTime(); //loop timer

        waitForStart();

        while (!isStopRequested() && opModeIsActive()) {
            //dpad up and down change both transfer speeds together, one step per press
            boolean transferUp = gamepad1.dpad_up && !lastDpadUp;
            boolean transferDown = gamepad1.dpad_down && !lastDpadDown;
            lastDpadUp = gamepad1.dpad_up;
            lastDpadDown = gamepad1.dpad_down;
            if (transferUp || transferDown) {
                transferChange += transferUp ? transferStep : -transferStep;
                //counted from the starting speeds, so hitting 0 or 1 doesn't change the gap between them
                Transfer.transferSpeed = Math.max(0, Math.min(1, startTransferSpeed + transferChange));
                Transfer.shootSpeed = Math.max(0, Math.min(1, startShootSpeed + transferChange));
            }

            flywheel.setFacingBack(turret.isFacingBack());
            double testVelocity = flywheel.getShotVelocity(); //lower when the turret faces back
            double error = flywheel.returnVel() - testVelocity;
            double percentError = (((flywheel.returnVel() - testVelocity)/testVelocity) * 100);

            flywheel.update(testVelocity, battery.getVoltage());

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
                transfer.runTransferNoSensor(Transfer.shootSpeed);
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

            telemetry.addData("Target", testVelocity);
            telemetry.addData("Actual", flywheel.returnVel());
            telemetry.addData("turret angle", turret.getAngle());
            telemetry.addData("facing back", turret.isFacingBack());
            telemetry.addData("transfer speed", Transfer.transferSpeed);
            telemetry.addData("transfer shoot speed", Transfer.shootSpeed);
            telemetry.addData("gate open", gate.isOpen());
            telemetry.addData("intake stopped", intake.isStopped());
            telemetry.addData("transfer stopped", transfer.isStopped());
            telemetry.addData("cs1 hue", intake.getHue());
            telemetry.addData("cs2 hue", transfer.getHue());
//            telemetry.addData("percentError", percentError);
//            telemetry.addData("error", error);
//            telemetry.addData("Flywheel power", flywheel.returnPower());
//            telemetry.addData("Battery voltage", battery.getVoltage());
//            telemetry.addData("loopMs", loopTimer.milliseconds());
//            telemetry.addData("shooting", gamepad1.right_bumper ? 1 : 0);
            loopTimer.reset();
            telemetry.update();
        }
    }
}