package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.ProgrammingBoards.Flywheel;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Gate;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Intake;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Light;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Transfer;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Turret;

//flywheel, intake and transfer run, for tuning the flywheel pidf
//left bumper runs intake and transfer with the color sensors
//right bumper opens the gate, waits, then runs both and ignores the color sensors
//gate is closed unless right bumper is held
//square outtakes both at full speed
//dpad up and down change the flywheel speed by 5
//light is red with no balls, orange with 2, green with 4, never flashes
//turret isn't powered, turn it by hand to test the lower speed and p when facing back
@TeleOp(name = "FlywheelTest")
public class FlywheelTest extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {

        //sends telemetry to both driver station and ftc dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Flywheel flywheel = new Flywheel(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);
        Gate gate = new Gate(hardwareMap); //starts closed
        Light light = new Light(hardwareMap);
        double color = 0.28; //red
        Turret turret = new Turret(hardwareMap); //only read, never powered
        turret.resetAngle(); //turret must face robot forward at init
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        boolean lastDpadUp = false;
        boolean lastDpadDown = false;
        double velocityChange = 0; //added to the flywheel speed, back to 0 every init

        ElapsedTime loopTimer = new ElapsedTime(); //loop timer

        waitForStart();

        while (!isStopRequested() && opModeIsActive()) {
            //dpad up and down change the flywheel speed, one step per press
            if (gamepad1.dpad_up && !lastDpadUp) {
                velocityChange += 5;
            }
            if (gamepad1.dpad_down && !lastDpadDown) {
                velocityChange -= 5;
            }
            lastDpadUp = gamepad1.dpad_up;
            lastDpadDown = gamepad1.dpad_down;

            flywheel.setFacingBack(turret.isFacingBack());
            double testVelocity = flywheel.getShotVelocity() + velocityChange; //lower when the turret faces back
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

            //light keeps its color while shooting until it's empty
            if (!gamepad1.right_bumper || gamepad1.square) {
                color = TeleTest.ballColor(false, intake, transfer);
            } else if (gate.isReady() && TeleTest.isEmpty(intake, transfer)) {
                color = 0.28; //red as soon as the last ball is gone
            }
            light.setColor(color);

            telemetry.addData("Target", testVelocity);
            telemetry.addData("Actual", flywheel.returnVel());
            telemetry.addData("velocity change", velocityChange);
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