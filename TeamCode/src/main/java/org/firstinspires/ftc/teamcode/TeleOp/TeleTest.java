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
//sticks drive, slower while shooting, brakes hard when they're let go, right trigger slows it down
//square resets the location to whichever corner it's in, picks the closest corner and heading from odometry
//hold triangle to aim with only the limelight, while the robot is still
//left stick click switches the ramp between up and down, starts up
//intakes by itself until it has 4 balls, transfer stops from cs2, then intake stops once cs1 sees the 4th ball
//right bumper opens the gate, waits, then shoots, works on red, orange and green
//if closeCheck is on, right bumper backs away from the hive and stops first when it's too close with 4 balls
//flywheel runs the whole time
//limelight aims the turret whenever it is sure, odometry fills in when it sees no tags
//turret only aims ahead for the robot speed while shooting
//useScaling makes flywheel speed go up with distance, speed and p go down a little when the turret faces back
//light is red with no balls, orange with 2, green with 4
//orange and green flash while the limelight and turret are locked on, solid blue for 1 second on a corner reset
//short buzz when the 4th ball is in
@Config
@TeleOp(name = "TeleTest")
public class TeleTest extends LinearOpMode {
    public static boolean useScaling = true; //false always uses the same speed and p, set before init

    public static boolean closeCheck = false; //off for now, true turns on backing up when it's too close to shoot

    public static double fullTime = 0.6; //seconds cs1 has to see a ball after the transfer stops before the intake stops

    @Override
    public void runOpMode() throws InterruptedException {
        //sends telemetry to both driver station and ftc dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Localizer localizer = Constants.createLocalizer(hardwareMap); //keeps track of where the robot is
        localizer.setPose(new Pose(-63, -63, 0)); //red left corner, robot faces 0
        Drivetrain drivetrain = new Drivetrain(hardwareMap);
        drivetrain.brakeMotors(); //motors hold still at 0 power
        Flywheel flywheel = new Flywheel(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);
        Gate gate = new Gate(hardwareMap); //starts closed
        Ramp ramp = new Ramp(hardwareMap);
        ramp.raise(); //goes up at init
        boolean rampDown = false;
        boolean lastStickButton = false;
        boolean lastSquare = false;
        boolean backingUp = false; //true while it drives itself away from the hive, until it has stopped
        boolean shooting = false; //stays true until the bumper is let go, even once the balls are gone
        boolean feeding = false; //true once the balls can go, stays true until the bumper is let go
        ElapsedTime shootTimer = new ElapsedTime(); //since shooting started
        boolean movingShot = false; //true if it was moving when the last ball was fed
        ElapsedTime releaseTimer = new ElapsedTime(); //since the bumper was let go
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
            //corner reset, works in any corner as long as the robot is pushed flat against both walls
            if (gamepad1.square && !lastSquare) {
                localizer.setPose(cornerPose(localizer.pose())); //closest corner to where odometry thinks it is
                turret.resetTagTrim();
                light.showBlue();
            }
            lastSquare = gamepad1.square;

            localizer.update();
            Pose pose = localizer.pose();
            Twist moving = localizer.twist();

            //drive
            double speed = gamepad1.left_stick_y;
            double turn = gamepad1.right_stick_x;
            double strafe = gamepad1.left_stick_x;

            //with closeCheck on, holding right bumper drives away from the hive to x = 56 and stops before it shoots
            //driver still controls y and turning, letting go of the bumper cancels it
            double fromMiddle = Math.abs(pose.x());
            boolean tooClose = closeCheck && fromMiddle < 42;
            double cos = Math.cos(pose.heading());
            double sin = Math.sin(pose.heading());
            double fieldVelX = moving.vx * cos - moving.vy * sin; //inches per second
            boolean backedUp = fromMiddle >= 56 && Math.abs(fieldVelX) < 3; //all the way back and stopped
            if (gamepad1.right_bumper) {
                releaseTimer.reset();
            }
            if (!gamepad1.right_bumper) {
                backingUp = false;
                //on the move it keeps shooting 0.3 seconds longer, so the gate doesn't close on a ball going through
                shooting = feeding && movingShot && releaseTimer.seconds() < 0.3;
            } else if (tooClose && color == Light.green) {
                //4 balls and too close, has to back up first, fewer than 4 can shoot from anywhere
                shooting = false;
                backingUp = true;
            } else if (backingUp) {
                if (backedUp) {
                    backingUp = false;
                    shooting = true;
                }
            } else {
                shooting = true;
            }
            if (backingUp) {
                double fieldX;
                if (fromMiddle < 56) {
                    //slows down close to 56, 0.7 is enough to keep moving
                    fieldX = Math.max(0.7, Math.min(1, (56 - fromMiddle) * 0.1)) * (pose.x() < 0 ? -1 : 1);
                } else {
                    fieldX = Math.max(-1, Math.min(1, -fieldVelX * 0.04)); //far enough, brakes
                }
                double fieldY = -speed * sin - strafe * cos; //forward and left are negative on the sticks
                speed = -(fieldX * cos + fieldY * sin);
                strafe = fieldX * sin - fieldY * cos;
            }

            double topSpeed = shooting ? 0.6 : backingUp ? 0.5 : 1; //slower while shooting
            double scale = topSpeed - (topSpeed - 0.4) * gamepad1.right_trigger; //0.4 speed with the trigger all the way pressed
            //keeps every wheel at 1 or less so it still goes the right direction
            //backing up only runs at half, so it can use more of each wheel when the robot is diagonal
            scale /= Math.max(1, (Math.abs(speed) + Math.abs(turn) + Math.abs(strafe)) * (backingUp ? 0.5 : 1));
            if (!backingUp && Math.abs(speed) + Math.abs(turn) + Math.abs(strafe) < 0.05) {
                //sticks let go, pushes against the way it's still moving so it doesn't drift
                drivetrain.driveMotors(brakePower(moving.vx, 3, 0.02),
                        brakePower(moving.omega, 0.3, 0.1),
                        brakePower(moving.vy, 3, 0.02));
            } else {
                drivetrain.driveMotors(speed * scale, turn * scale, strafe * scale);
            }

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

            boolean still = Math.hypot(moving.vx, moving.vy) < 3 && Math.abs(Math.toDegrees(moving.omega)) < 10;
            if (gamepad1.triangle && still) {
                //only the tags, no odometry, holds its aim if it can't see any
                if (!turret.aimAtTag(pose)) {
                    turret.holdTarget();
                }
            } else {
                turret.aimWithLimelight(pose, moving, shooting);
                //locked on but odometry was really off, fixes the location, light turns blue like a corner reset
                Pose realPose = turret.fixOdometry(pose, still);
                if (realPose != null) {
                    localizer.setPose(realPose);
                    pose = realPose;
                    light.showBlue();
                }
            }
            if (useScaling) {
                //faster from far
                //while shooting it also counts how the robot is moving
                flywheel.setDistance(shooting ? turret.getMovingDistance(pose) : Turret.getDistanceToGoal(pose));
                flywheel.setFacingBack(turret.isFacingBack()); //lower speed and p when facing back
                flywheel.setSideways(turret.isSideways()); //slightly lower when sideways
                flywheel.setLevelWithGoal(Math.abs(pose.y() - Turret.goalY) <= 9); //slightly lower when y is near -13
            }

            flywheel.update(flywheel.getShotVelocity(), battery.getVoltage());

            //only open while shooting
            if (shooting) {
                gate.open();
            } else {
                gate.close();
            }

            //waits for the turret to turn to the shoot on the move angle, 0.4 seconds at most
            if (!shooting) {
                feeding = false;
                shootTimer.reset();
            } else if (gate.isReady() && (turret.aimReady() || shootTimer.seconds() > 0.4)) {
                feeding = true;
            }

            if (feeding) {
                //shoots, ignores the color sensors
                intake.runIntakeNoSensor(Intake.intakeSpeed);
                if (gamepad1.right_bumper) { //stays the same after letting go, even if the robot stops
                    movingShot = !still;
                }
                transfer.runTransferNoSensor(Transfer.shootSpeed);
            } else if (!shooting && !preloaded) {
                //always intaking, transfer stops from cs2, intake stops once all 4 are in
                intake.runIntakeNoSensor(full ? 0 : Intake.intakeSpeed);
                transfer.runTransfer(1);
            } else {
                //still has the 4 balls it started with or it's not ready to shoot yet
                intake.runIntakeNoSensor(0);
                transfer.runTransfer(0);
            }

            //light keeps its color while shooting until it's empty, then checks what's left
            if (shooting) {
                if (feeding) {
                    preloaded = false;
                    if (isEmpty(intake, transfer)) {
                        color = 0.28; //red as soon as the last ball is gone
                    }
                    transferFull = false;
                    full = false;
                }
            } else if (!backingUp) {
                if (transfer.isStopped()) {
                    transferFull = true;
                    transferTimer.reset();
                } else if (transferTimer.seconds() > 0.5) { //lost the balls for half a second
                    transferFull = false;
                    full = false;
                }
                //time only counts after the transfer stops, so the 3rd ball going by doesn't count
                if (!transferFull) {
                    fullTimer.reset();
                }
                if (transferFull && fullTimer.seconds() >= fullTime && intake.seesYellowFor(fullTime)) {
                    if (!full) {
                        gamepad1.rumble(100); //very short buzz, 4th ball is in
                    }
                    full = true; //stays full until it shoots or cs2 loses the balls
                }
                color = preloaded ? Light.green : ballColor(full, intake, transfer);
            }
            light.showBalls(color, turret.isLocked());

            telemetry.addData("Target", flywheel.getShotVelocity());
            telemetry.addData("Actual", flywheel.returnVel());
            telemetry.addData("shot p", flywheel.getShotP());
            telemetry.addData("distance", Turret.getDistanceToGoal(pose));
            telemetry.addData("ramp", rampDown ? "down" : "up");
            telemetry.addData("gate open", gate.isOpen());
            telemetry.addData("transfer stopped", transfer.isStopped());
            telemetry.addData("light", color == Light.green ? "green" : color == Light.orange ? "orange" : "red");
            telemetry.addData("cs1 sees ball", intake.seesYellowFor(fullTime));
            telemetry.addData("cs1 hue", intake.getHue());
            telemetry.addData("cs2 hue", transfer.getHue());
            telemetry.addData("pose", "x %.1f  y %.1f  heading %.1f", pose.x(), pose.y(),
                    Math.toDegrees(pose.heading()));
            telemetry.addData("turret angle", turret.getAngle());
            telemetry.addData("locked on", turret.isLocked());
            telemetry.addData("limelight", turret.getLimelightStatus());
            telemetry.addData("limelight nudge", turret.getTagTrim());
            telemetry.addData("tags seen", turret.getTagCount());
            telemetry.addData("turret target", turret.getTargetAngle());
            telemetry.addData("turret error", turret.getTargetAngle() - turret.getAngle()); //degrees, positive means it needs to go left
            telemetry.update();
        }
    }

    //light color for the balls inside, faster than full because it doesn't wait for the transfer to stop
    static double ballColor(boolean full, Intake intake, Transfer transfer) {
        if (!transfer.seesYellowFor(0.25)) { //0.25 seconds of yellow counts as 2 balls
            return 0.28; //red
        }
        return full || intake.seesYellowFor(0.25) ? Light.green : Light.orange; //a ball just going by cs1 is quicker than 0.25
    }

    //true once both sensors have seen nothing for a moment
    static boolean isEmpty(Intake intake, Transfer transfer) {
        return intake.emptyFor(0.3) && transfer.emptyFor(0.3);
    }

    //the closest corner to this pose, facing the closest of 0, 90, 180 or 270
    static Pose cornerPose(Pose pose) {
        return new Pose(pose.x() < 0 ? -63 : 63, pose.y() < 0 ? -63 : 63,
                Math.PI / 2 * Math.round(pose.heading() / (Math.PI / 2)));
    }

    //power that stops the robot, more when it's faster, 0 once it's slower than stopped so the motor brakes hold it
    //sticks are backwards from the robot's directions, so the same sign pushes against the move
    static double brakePower(double velocity, double stopped, double gain) {
        if (Math.abs(velocity) < stopped) {
            return 0;
        }
        return Math.max(-0.6, Math.min(0.6, velocity * gain)); //max 0.6 so the wheels don't slip
    }
}
