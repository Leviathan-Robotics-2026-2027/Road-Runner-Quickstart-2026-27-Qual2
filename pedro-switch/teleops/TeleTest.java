package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.ProgrammingBoards.Drivetrain;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Flywheel;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Gate;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Intake;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Light;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Ramp;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Transfer;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Turret;
import org.firstinspires.ftc.teamcode.pedro.Constants;

//everything is on gamepad 1
//sticks drive, right trigger slows it down
//left stick click switches the ramp between up and down, starts up
//left bumper intakes, transfer stops from cs2
//right bumper opens the gate, waits, then shoots
//flywheel runs the whole time
//turret aims at the red hive with the limelight only, faces straight forward when it can't see it
//turn on autoAim to use odometry too
//light is red with no balls, yellow with 2, green with 4, starts green
@Config
@TeleOp(name = "TeleTest")
public class TeleTest extends LinearOpMode {
    public static double driveSpeed = 1; //normal driving speed, 0 to 1
    public static double brakeSpeed = 0.4; //speed with right trigger all the way pressed

    //false only aims with the limelight and skips odometry, set before init
    public static boolean autoAim = false;

    //red left corner, robot faces 0, only used with autoAim
    public static double startX = -60;
    public static double startY = -60;
    public static double startHeading = 0; //degrees

    //limelight aim only works below these speeds
    public static double tagAimMaxSpeed = 3; //inches per second
    public static double tagAimMaxTurn = 10; //degrees per second

    public static double tagLostTime = 0.5; //seconds without tags before the turret goes back to straight

    public static double fullTime = 0.2; //seconds cs1 has to see a ball before the light turns green
    public static double lostTime = 0.5; //seconds cs2 can lose the balls before the light goes red

    @Override
    public void runOpMode() throws InterruptedException {
        //sends telemetry to both driver station and ftc dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        //only keeps track of where the robot is
        Localizer localizer = null;
        if (autoAim) {
            localizer = Constants.createLocalizer(hardwareMap);
            localizer.setPose(new Pose(startX, startY, Math.toRadians(startHeading)));
        }
        Drivetrain drivetrain = new Drivetrain(hardwareMap);
        drivetrain.brakeMotors(); //stops when the sticks are let go
        Flywheel flywheel = new Flywheel(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);
        Gate gate = new Gate(hardwareMap); //starts closed
        Ramp ramp = new Ramp(hardwareMap);
        ramp.raise(); //goes up at init
        boolean rampDown = false;
        boolean lastStickButton = false;
        Turret turret = new Turret(hardwareMap);
        turret.resetAngle(); //turret must face robot forward at init
        boolean sawTag = false;
        ElapsedTime tagTimer = new ElapsedTime(); //since the limelight last saw a tag
        Light light = new Light(hardwareMap);
        light.setColor(Light.green); //starts with 4 balls
        boolean preloaded = true; //stays green until the first shot
        boolean transferFull = false; //true once cs2 stops the transfer
        boolean full = false; //true once cs1 sees the 4th ball
        ElapsedTime transferTimer = new ElapsedTime(); //since cs2 last saw balls
        double color = Light.green;
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        waitForStart();

        while (opModeIsActive()) {
            //drive
            double speed = gamepad1.left_stick_y;
            double turn = gamepad1.right_stick_x;
            double strafe = gamepad1.left_stick_x;
            double scale = driveSpeed - (driveSpeed - brakeSpeed) * gamepad1.right_trigger;
            //keeps every wheel at 1 or less so it still goes the right direction
            scale /= Math.max(1, Math.abs(speed) + Math.abs(turn) + Math.abs(strafe));
            drivetrain.driveMotors(speed * scale, turn * scale, strafe * scale);

            //one switch per click
            if (gamepad1.left_stick_button && !lastStickButton) {
                rampDown = !rampDown;
            }
            lastStickButton = gamepad1.left_stick_button;
            if (rampDown) {
                ramp.drop();
            } else {
                ramp.raise();
            }

            String turretMode = "locked straight";
            if (localizer != null) {
                localizer.update();
                Twist robotVel = localizer.twist();
                Pose pose = localizer.pose();
                boolean moving = Math.hypot(robotVel.vx, robotVel.vy) > tagAimMaxSpeed
                        || Math.abs(Math.toDegrees(robotVel.omega)) > tagAimMaxTurn;

                //limelight aims while shooting, this location aim is for everything else or no tags seen
                boolean tagAim = gamepad1.right_bumper && !moving && turret.aimAtTag(pose);
                if (!tagAim) {
                    turret.aimAtGoal(pose, robotVel);
                }
                flywheel.setFacingBack(turret.isFacingBack()); //lower speed and p when facing back, only with odometry
                turretMode = tagAim ? "limelight" : "location";
                telemetry.addData("pose", "x %.1f  y %.1f  heading %.1f", pose.x(), pose.y(),
                        Math.toDegrees(pose.heading()));
            } else if (turret.aimAtTag()) {
                turretMode = "limelight";
                sawTag = true;
                tagTimer.reset();
            } else if (sawTag && tagTimer.seconds() < tagLostTime) {
                turret.holdTarget(); //quick dropout, keeps the last aim
                turretMode = "limelight, lost the tags";
            } else {
                sawTag = false;
                turret.aimAtAngle(0); //locked straight
            }

            flywheel.update(flywheel.getShotVelocity(), battery.getVoltage());

            //only open while shooting
            if (gamepad1.right_bumper) {
                gate.open();
            } else {
                gate.close();
            }

            if (gamepad1.right_bumper && gate.isReady()) {
                //shoots, ignores the color sensors
                intake.runIntakeNoSensor(Intake.intakeSpeed);
                transfer.runTransferNoSensor(Transfer.shootSpeed);
            } else if (gamepad1.left_bumper && !gamepad1.right_bumper) {
                //transfer stops from cs2, intake keeps running
                intake.runIntakeNoSensor(Intake.intakeSpeed);
                transfer.runTransfer(1);
            } else {
                //nothing pressed or the gate is still opening
                intake.runIntakeNoSensor(0);
                transfer.runTransfer(0);
            }

            //light keeps its color while shooting, then checks what's left
            if (!gamepad1.right_bumper && !preloaded) {
                if (transfer.isStopped()) {
                    transferFull = true;
                    transferTimer.reset();
                } else if (transferTimer.seconds() > lostTime) {
                    transferFull = false;
                    full = false;
                }
                if (transferFull && intake.seesYellowFor(fullTime)) {
                    full = true; //stays green until it shoots or cs2 loses the balls
                }
                color = full ? Light.green : transferFull ? Light.yellow : Light.red;
            } else if (gate.isReady()) {
                preloaded = false;
                transferFull = false;
                full = false;
            }
            light.setColor(color); //sent every loop so it's never off

            telemetry.addData("Target", flywheel.getShotVelocity());
            telemetry.addData("Actual", flywheel.returnVel());
            telemetry.addData("ramp", rampDown ? "down" : "up");
            telemetry.addData("gate open", gate.isOpen());
            telemetry.addData("transfer stopped", transfer.isStopped());
            telemetry.addData("light", color == Light.green ? "green" : color == Light.yellow ? "yellow" : "red");
            telemetry.addData("cs1 sees ball", intake.seesYellowFor(fullTime));
            telemetry.addData("cs1 hue", intake.getHue());
            telemetry.addData("cs2 hue", transfer.getHue());
            telemetry.addData("turret aim", turretMode);
            telemetry.addData("turret angle", turret.getAngle());
            telemetry.addData("turret target", turret.getTargetAngle());
            telemetry.addData("seconds since tag", tagTimer.seconds());
            telemetry.addData("limelight found", turret.hasLimelight());
            telemetry.addData("tags seen", turret.getTagCount());
            telemetry.update();
        }
    }
}
