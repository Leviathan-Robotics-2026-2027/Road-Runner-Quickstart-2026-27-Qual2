package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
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
//triangle drives to the shooting spot facing the hive, triangle again or moving a stick cancels it
//left stick click switches the ramp between up and down, starts up
//intakes by itself until it has 4 balls, transfer stops from cs2, then intake stops once cs1 sees the 4th ball
//right bumper opens the gate, waits, then shoots, works on red, yellow and green
//if it's blue, right bumper backs away from the hive and stops first, then shoots
//flywheel runs the whole time
//turret aims at the red hive with the limelight, odometry fills in when it sees no tags
//can shoot while moving, the turret and flywheel both make up for the robot's speed
//useScaling makes flywheel speed and p go up with distance, down a little when the turret faces back
//light is red with no balls, yellow with 2, green with 4, starts green, blue with 4 when too close to shoot
//light blinks purple when it hasn't seen a tag for 3 seconds, flashes white with 15 seconds left
//short buzz when the 4th ball is in
@Config
@TeleOp(name = "TeleTest")
public class TeleTest extends LinearOpMode {
    public static boolean useScaling = true; //false always uses the same speed and p, set before init

    public static double fullTime = 0.6; //seconds cs1 has to see a ball after the transfer stops before the intake stops and the light turns green

    @Override
    public void runOpMode() throws InterruptedException {
        //sends telemetry to both driver station and ftc dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Follower follower = Constants.create(hardwareMap); //only drives when triangle is pressed
        Localizer localizer = follower.localizer; //keeps track of where the robot is
        localizer.setPose(new Pose(-63, -63, 0)); //red left corner, robot faces 0
        follower.update(); //starts stopped and braking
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
        boolean lastTriangle = false;
        boolean goingToSpot = false; //true while it drives itself to the shooting spot
        boolean sticksLetGo = false; //sticks only cancel it after they were let go once
        ElapsedTime spotTimer = new ElapsedTime(); //since triangle was pressed
        ElapsedTime tagTimer = new ElapsedTime(); //since the limelight last saw a tag
        ElapsedTime matchTimer = new ElapsedTime(); //since start
        boolean backingUp = false; //true while it drives itself away from the hive, until it has stopped
        boolean shooting = false; //stays true until the bumper is let go, even once the balls are gone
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
        matchTimer.reset();
        tagTimer.reset();

        while (opModeIsActive()) {
            //corner reset, works in any corner as long as the robot is pushed flat against both walls
            if (gamepad1.square && !lastSquare) {
                localizer.setPose(cornerPose(localizer.pose())); //closest corner to where odometry thinks it is
                turret.resetTagTrim();
                goingToSpot = false;
            }
            lastSquare = gamepad1.square;

            //drives to the shooting spot on this side, turns to face the hive on the way
            if (gamepad1.triangle && !lastTriangle) {
                goingToSpot = !goingToSpot;
                if (goingToSpot) {
                    Pose from = localizer.pose();
                    Pose spot = shootSpot(from);
                    sticksLetGo = false;
                    spotTimer.reset();
                    drivetrain.brakeMotors(); //clears the stick driving first
                    follower.follow(Paths.line(from, spot).linear(from, spot));
                }
            }
            lastTriangle = gamepad1.triangle;

            double sticks = Math.abs(gamepad1.left_stick_y) + Math.abs(gamepad1.left_stick_x) + Math.abs(gamepad1.right_stick_x);
            if (goingToSpot) {
                follower.update(); //also updates the location
                sticksLetGo = sticksLetGo || sticks < 0.05;
                //done, cancelled or blocked by something
                if (isAt(shootSpot(localizer.pose()), localizer) || (sticksLetGo && sticks > 0.1) || spotTimer.seconds() > 4) {
                    goingToSpot = false;
                }
            } else {
                localizer.update();
            }
            if (!goingToSpot && !follower.idle()) {
                follower.stop();
                follower.drivetrain.stop(); //gives driving back
            }
            Pose pose = localizer.pose();
            Twist moving = localizer.twist();

            //drive
            double speed = gamepad1.left_stick_y;
            double turn = gamepad1.right_stick_x;
            double strafe = gamepad1.left_stick_x;

            //blue light, holding right bumper drives away from the hive to x = 56 and stops before it shoots
            //driver still controls y and turning, letting go of the bumper cancels it
            double fromMiddle = Math.abs(pose.x());
            boolean tooClose = fromMiddle < 42;
            double cos = Math.cos(pose.heading());
            double sin = Math.sin(pose.heading());
            double fieldVelX = moving.vx * cos - moving.vy * sin; //inches per second
            boolean backedUp = fromMiddle >= 56 && Math.abs(fieldVelX) < 3; //all the way back and stopped
            if (!gamepad1.right_bumper) {
                backingUp = false;
                shooting = false;
            } else if (goingToSpot) {
                backingUp = false;
                shooting = false; //shoots once it's at the spot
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

            double topSpeed = shooting || backingUp ? 0.5 : 0.8; //slower while shooting
            double scale = topSpeed - (topSpeed - 0.4) * gamepad1.right_trigger; //0.4 speed with the trigger all the way pressed
            //keeps every wheel at 1 or less so it still goes the right direction
            //backing up only runs at half, so it can use more of each wheel when the robot is diagonal
            scale /= Math.max(1, (Math.abs(speed) + Math.abs(turn) + Math.abs(strafe)) * (backingUp ? 0.5 : 1));
            if (goingToSpot) {
                //follower is driving
            } else if (!backingUp && sticks < 0.05) {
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

            //turret always aims at the hive from where the robot is
            //limelight aims whenever it sees the tags, odometry only fills in between pictures and when there are none
            turret.aimWithLimelight(pose, moving);
            if (useScaling) {
                //faster and more p from far, uses the moving distance while shooting
                flywheel.setDistance(shooting ? Turret.getShotDistance(pose, moving) : Turret.getDistanceToGoal(pose));
                flywheel.setFacingBack(turret.isFacingBack()); //lower speed and p when facing back
            }

            flywheel.update(flywheel.getShotVelocity(), battery.getVoltage());

            //only open while shooting
            if (shooting) {
                gate.open();
            } else {
                gate.close();
            }

            if (shooting && gate.isReady()) {
                //shoots, ignores the color sensors
                intake.runIntakeNoSensor(Intake.intakeSpeed);
                transfer.runTransferNoSensor(Transfer.shootSpeed);
            } else if (!shooting && !preloaded) {
                //always intaking, transfer stops from cs2, intake stops once all 4 are in
                intake.runIntakeNoSensor(full ? 0 : Intake.intakeSpeed);
                transfer.runTransfer(1);
            } else {
                //still has the 4 balls it started with or the gate is still opening
                intake.runIntakeNoSensor(0);
                transfer.runTransfer(0);
            }

            //light keeps its color while shooting or backing up, then checks what's left
            if (shooting) {
                if (gate.isReady()) {
                    preloaded = false;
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
                    full = true; //stays green until it shoots or cs2 loses the balls
                }
                color = full || preloaded ? Light.green : transferFull ? Light.yellow : 0.28; //red
            }
            boolean blue = tooClose && color == Light.green; //has 4 balls but too close to shoot
            double shown = blue ? 0.611 : color;
            if (turret.getTagCount() > 0) {
                tagTimer.reset();
            }
            if (tagTimer.seconds() > 3 && tagTimer.seconds() % 1 < 0.25) {
                shown = 0.722; //purple blink once a second, only aiming with odometry
            }
            if (matchTimer.seconds() >= 105 && matchTimer.seconds() < 108) {
                shown = matchTimer.seconds() % 0.3 < 0.15 ? 1 : 0; //flashes white for 3 seconds, 15 seconds left
            }
            light.setColor(shown);

            telemetry.addData("Target", flywheel.getShotVelocity());
            telemetry.addData("Actual", flywheel.returnVel());
            telemetry.addData("shot p", flywheel.getShotP());
            telemetry.addData("distance", Turret.getDistanceToGoal(pose));
            telemetry.addData("ramp", rampDown ? "down" : "up");
            telemetry.addData("gate open", gate.isOpen());
            telemetry.addData("transfer stopped", transfer.isStopped());
            telemetry.addData("light", blue ? "blue" : color == Light.green ? "green" : color == Light.yellow ? "yellow" : "red");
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

    //same shooting spot as the last qual, on whichever side the robot is on, facing the hive
    static Pose shootSpot(Pose pose) {
        double x = pose.x() > Turret.sideLineX ? 54 : -54;
        double y = 11 * Math.signum(Turret.goalY);
        return new Pose(x, y, Math.atan2(Turret.goalY - y, Turret.getGoalX(pose) - x));
    }

    //true once the robot is stopped within 2 inches and 4 degrees of the spot
    static boolean isAt(Pose spot, Localizer localizer) {
        Pose pose = localizer.pose();
        Twist moving = localizer.twist();
        double turned = Math.IEEEremainder(pose.heading() - spot.heading(), 2 * Math.PI);
        return pose.distance(spot) < 2 && Math.abs(Math.toDegrees(turned)) < 4
                && Math.hypot(moving.vx, moving.vy) < 3 && Math.abs(moving.omega) < 0.2;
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
