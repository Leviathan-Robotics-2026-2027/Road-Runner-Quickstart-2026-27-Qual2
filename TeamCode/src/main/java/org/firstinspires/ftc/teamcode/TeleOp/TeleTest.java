package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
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
//sticks drive, right trigger slows it down, slows by itself going into a wall
//square resets the location to the start corner
//left stick click switches the ramp between up and down, starts up
//intakes by itself until it has 4 balls, transfer stops from cs2, then intake stops once cs1 sees the 4th ball
//right bumper opens the gate, waits, then shoots
//flywheel runs the whole time
//turret aims at the red hive with odometry, limelight fixes what's left
//useScaling makes flywheel speed and p go up with distance, down a little when the turret faces back, off for now
//light is red with no balls, yellow with 2, green with 4, starts green
@Config
@TeleOp(name = "TeleTest")
public class TeleTest extends LinearOpMode {
    public static double driveSpeed = 1; //normal driving speed, 0 to 1
    public static double brakeSpeed = 0.4; //speed with right trigger all the way pressed

    public static boolean useScaling = false; //false always uses the same speed and p, set before init

    //red left corner, robot faces 0
    public static double startX = -63;
    public static double startY = -63;
    public static double startHeading = 0; //degrees

    //wall slowdown, uses the robot's location
    public static double wallSpot = 63; //inches from the field center to the robot's center when it touches a wall
    public static double wallSlowDistance = 2; //inches from the wall where it starts slowing down
    public static double wallMinSpeed = 0.2; //0 to 1, how much speed is left right at the wall

    public static double fullTime = 0.6; //seconds cs1 has to see a ball after the transfer stops before the intake stops and the light turns green
    public static double lostTime = 0.5; //seconds cs2 can lose the balls before the light goes red

    @Override
    public void runOpMode() throws InterruptedException {
        //sends telemetry to both driver station and ftc dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        //only keeps track of where the robot is
        Localizer localizer = Constants.createLocalizer(hardwareMap);
        localizer.setPose(new Pose(startX, startY, Math.toRadians(startHeading)));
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
        boolean lastSquare = false;
        Turret turret = new Turret(hardwareMap);
        turret.resetAngle(); //turret must face robot forward at init
        Light light = new Light(hardwareMap);
        light.setColor(Light.green); //starts with 4 balls
        boolean preloaded = true; //stays green until the first shot
        boolean transferFull = false; //true once cs2 stops the transfer
        boolean full = false; //true once cs1 sees the 4th ball
        ElapsedTime fullTimer = new ElapsedTime(); //since the transfer stopped
        ElapsedTime transferTimer = new ElapsedTime(); //since cs2 last saw balls
        double color = Light.green;
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        waitForStart();

        while (opModeIsActive()) {
            //corner reset, robot has to be in the start corner facing the start heading
            if (gamepad1.square && !lastSquare) {
                localizer.setPose(new Pose(startX, startY, Math.toRadians(startHeading)));
                turret.resetTagTrim();
            }
            lastSquare = gamepad1.square;

            localizer.update();
            Pose pose = localizer.pose();

            //drive
            double speed = gamepad1.left_stick_y;
            double turn = gamepad1.right_stick_x;
            double strafe = gamepad1.left_stick_x;

            //slows down only the part of the move that's going into a wall
            double cos = Math.cos(pose.heading());
            double sin = Math.sin(pose.heading());
            //sticks to field directions, forward and left are negative on the sticks
            double fieldX = dampWall(-speed * cos + strafe * sin, pose.x());
            double fieldY = dampWall(-speed * sin - strafe * cos, pose.y());
            //back to stick directions
            speed = -(fieldX * cos + fieldY * sin);
            strafe = fieldX * sin - fieldY * cos;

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

            //turret always aims at the hive from where the robot is
            turret.updateTagTrim(pose, localizer.twist());
            turret.aimAtGoal(pose, localizer.twist());
            if (useScaling) {
                flywheel.setDistance(Turret.getDistanceToGoal(pose)); //faster and more p from far
                flywheel.setFacingBack(turret.isFacingBack()); //lower speed and p when facing back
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
            } else if (!gamepad1.right_bumper && !preloaded) {
                //always intaking, transfer stops from cs2, intake stops once all 4 are in
                intake.runIntakeNoSensor(full ? 0 : Intake.intakeSpeed);
                transfer.runTransfer(1);
            } else {
                //still has the 4 balls it started with or the gate is still opening
                intake.runIntakeNoSensor(0);
                transfer.runTransfer(0);
            }

            //light keeps its color while shooting, then checks what's left
            if (!gamepad1.right_bumper) {
                if (transfer.isStopped()) {
                    transferFull = true;
                    transferTimer.reset();
                } else if (transferTimer.seconds() > lostTime) {
                    transferFull = false;
                    full = false;
                }
                //time only counts after the transfer stops, so the 3rd ball going by doesn't count
                if (!transferFull) {
                    fullTimer.reset();
                }
                if (transferFull && fullTimer.seconds() >= fullTime && intake.seesYellowFor(fullTime)) {
                    full = true; //stays green until it shoots or cs2 loses the balls
                }
                color = full || preloaded ? Light.green : transferFull ? Light.yellow : Light.red;
            } else if (gate.isReady()) {
                preloaded = false;
                transferFull = false;
                full = false;
            }
            light.setColor(color); //sent every loop so it's never off

            telemetry.addData("Target", flywheel.getShotVelocity());
            telemetry.addData("Actual", flywheel.returnVel());
            telemetry.addData("shot p", flywheel.getShotP());
            telemetry.addData("distance", Turret.getDistanceToGoal(pose));
            telemetry.addData("ramp", rampDown ? "down" : "up");
            telemetry.addData("gate open", gate.isOpen());
            telemetry.addData("transfer stopped", transfer.isStopped());
            telemetry.addData("light", color == Light.green ? "green" : color == Light.yellow ? "yellow" : "red");
            telemetry.addData("cs1 sees ball", intake.seesYellowFor(fullTime));
            telemetry.addData("cs1 hue", intake.getHue());
            telemetry.addData("cs2 hue", transfer.getHue());
            telemetry.addData("pose", "x %.1f  y %.1f  heading %.1f", pose.x(), pose.y(),
                    Math.toDegrees(pose.heading()));
            telemetry.addData("turret angle", turret.getAngle());
            telemetry.addData("limelight", turret.getLimelightStatus());
            telemetry.addData("limelight nudge", turret.getTagTrim());
            telemetry.addData("tags seen", turret.getTagCount());
            telemetry.addData("turret target", turret.getTargetAngle());
            telemetry.addData("turret error", turret.getTargetAngle() - turret.getAngle()); //degrees, positive means it needs to go left
            telemetry.update();
        }
    }

    //slows a move along x or y when it's close to that wall, moving away is never slowed
    private static double dampWall(double power, double position) {
        double distance = wallSpot - Math.abs(position);
        if (power * position <= 0 || distance >= wallSlowDistance) {
            return power;
        }
        double amount = Math.max(0, distance / wallSlowDistance); //1 at the start of the slowdown, 0 at the wall
        return power * (wallMinSpeed + amount * (1 - wallMinSpeed));
    }
}
