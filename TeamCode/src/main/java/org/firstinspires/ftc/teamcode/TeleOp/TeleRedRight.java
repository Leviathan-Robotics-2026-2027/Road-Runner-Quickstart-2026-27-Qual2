package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.ProgrammingBoards.AutonEnd;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Drivetrain;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Flywheel;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Gate;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Intake;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Light;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Ramp;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Transfer;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Turret;
import org.firstinspires.ftc.teamcode.pedro.Constants;

//match teleop, same controls as last qual, starts where AutoRedRight ended
//gamepad 1:
//  sticks drive at full speed, right trigger slows it down
//  right bumper switches the ramp between up and down
//  triangle drives to the shooting spot and waits for gamepad 2 to shoot, triangle again cancels
//gamepad 2:
//  hold left bumper to intake, hold square to spit out
//  hold right bumper to shoot, gamepad 1 can't drive until it's let go
//  while gamepad 1 is frozen: left stick or triggers drive forward and back, dpad left and right strafe
//  triggers turn the turret by hand, cross locks it straight, hold triangle to aim with only the limelight
//  dpad up and down change the flywheel speed, circle resets the location in the closest corner
@TeleOp(name = "TeleRedRight")
public class TeleRedRight extends LinearOpMode {
    //TeleTestDualController changes these
    protected boolean useAutonEnd = true; //false always starts in the corner
    protected Pose corner = new Pose(63, -63, Math.PI); //red right corner, robot faces 180

    //what gamepad 1's triangle is doing
    private enum Mode {
        DRIVING, //gamepad 1 drives normally
        GOING, //driving itself to the shooting spot
        WAITING, //at the spot, waiting for gamepad 2 to hold right bumper
        SHOOTING //gamepad 2 is holding right bumper
    }

    @Override
    public void runOpMode() throws InterruptedException {
        //sends telemetry to both driver station and ftc dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Follower follower = Constants.create(hardwareMap); //only drives when triangle is pressed
        Localizer localizer = follower.localizer; //keeps track of where the robot is
        //starts where auton ended, or the corner if auton didn't run
        boolean fromAuton = useAutonEnd && AutonEnd.pose != null;
        localizer.setPose(fromAuton ? AutonEnd.pose : corner);
        follower.update(); //starts stopped and braking
        Drivetrain drivetrain = new Drivetrain(hardwareMap);
        drivetrain.brakeMotors();
        Flywheel flywheel = new Flywheel(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);
        Gate gate = new Gate(hardwareMap); //starts closed
        Ramp ramp = new Ramp(hardwareMap);
        ramp.raise(); //goes up at init
        Turret turret = new Turret(hardwareMap);
        if (!fromAuton) {
            turret.resetAngle(); //turret must face robot forward at init, after auton it keeps its angle
        }
        Light light = new Light(hardwareMap);
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        Mode mode = Mode.DRIVING;
        boolean frozen = false; //true while gamepad 1 can't drive
        boolean rampDown = false;
        boolean turretLocked = false;
        double velocityAdjust = 0; //added to the flywheel speed by the gamepad 2 dpad
        boolean warnedEnd = false;
        boolean lastTriangle = false;
        boolean lastRampButton = false;
        boolean lastCircle = false;
        boolean lastCross = false;
        boolean lastDpadUp = false;
        boolean lastDpadDown = false;
        boolean transferFull = false; //true once cs2 stops the transfer
        boolean full = false; //true once cs1 sees the 4th ball
        double color = 0.28; //red
        ElapsedTime fullTimer = new ElapsedTime(); //since the transfer got full
        ElapsedTime transferTimer = new ElapsedTime(); //since cs2 last saw balls
        ElapsedTime spotTimer = new ElapsedTime(); //since triangle was pressed
        ElapsedTime tagTimer = new ElapsedTime(); //since the limelight last saw a tag
        ElapsedTime matchTimer = new ElapsedTime(); //since start

        telemetry.addData("starting from", fromAuton ? "where auton ended" : "the corner, turret must face straight");
        telemetry.addData("pose", "x %.1f  y %.1f  heading %.1f", localizer.pose().x(), localizer.pose().y(),
                Math.toDegrees(localizer.pose().heading()));
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;
        AutonEnd.pose = null; //only used once
        matchTimer.reset();
        tagTimer.reset();

        while (opModeIsActive()) {
            //teleop is over at 2 minutes, rumbles until it's stopped
            if (!warnedEnd && matchTimer.seconds() >= 120) {
                gamepad1.rumble(Gamepad.RUMBLE_DURATION_CONTINUOUS);
                gamepad2.rumble(Gamepad.RUMBLE_DURATION_CONTINUOUS);
                warnedEnd = true;
            }

            //resets the location to the closest corner, push flat against both walls first
            if (gamepad2.circle && !lastCircle) {
                localizer.setPose(TeleTest.cornerPose(localizer.pose()));
                turret.resetTagTrim();
                if (mode == Mode.GOING) {
                    mode = Mode.DRIVING;
                }
                gamepad1.rumble(500); //so everyone knows the reset happened
                gamepad2.rumble(500);
            }
            lastCircle = gamepad2.circle;

            //drives to the shooting spot on this side, turns to face the hive on the way
            if (gamepad1.triangle && !lastTriangle) {
                if (mode == Mode.DRIVING) {
                    Pose from = localizer.pose();
                    Pose spot = TeleTest.shootSpot(from);
                    spotTimer.reset();
                    drivetrain.brakeMotors(); //clears the stick driving first
                    follower.follow(Paths.line(from, spot).linear(from, spot));
                    mode = Mode.GOING;
                } else if (mode != Mode.SHOOTING) {
                    mode = Mode.DRIVING; //cancelled
                }
            }
            lastTriangle = gamepad1.triangle;

            if (mode == Mode.GOING) {
                follower.update(); //also updates the location
                if (TeleTest.isAt(TeleTest.shootSpot(localizer.pose()), localizer) || spotTimer.seconds() > 4) {
                    mode = Mode.WAITING;
                    gamepad2.rumble(500); //tells gamepad 2 to shoot
                }
            } else {
                localizer.update();
            }
            if (mode != Mode.GOING && !follower.idle()) {
                follower.stop();
                follower.drivetrain.stop(); //gives driving back
            }
            Pose pose = localizer.pose();
            Twist moving = localizer.twist();

            //waits until it's at the spot before shooting
            boolean shooting = gamepad2.right_bumper && mode != Mode.GOING;
            if (mode == Mode.WAITING && shooting) {
                mode = Mode.SHOOTING;
            } else if (mode == Mode.SHOOTING && !shooting) {
                mode = Mode.DRIVING;
            }
            boolean wasFrozen = frozen;
            frozen = shooting || mode == Mode.WAITING;
            if (wasFrozen && !frozen && !gamepad1.triangle) {
                gamepad1.rumble(300); //driving is back
            }

            //drive, forward and left are negative on the sticks
            double speed = gamepad1.left_stick_y;
            double turn = gamepad1.right_stick_x;
            double strafe = gamepad1.left_stick_x;
            double scale = 1 - 0.6 * gamepad1.right_trigger; //0.4 speed with the trigger all the way pressed
            if (frozen) {
                //slow, about 24 inches per second, strafing needs more power for the same speed
                double forward = gamepad2.left_trigger - gamepad2.right_trigger - gamepad2.left_stick_y;
                speed = Math.abs(forward) < 0.1 ? 0 : -0.37 * Math.max(-1, Math.min(1, forward));
                strafe = gamepad2.dpad_left ? -0.48 : gamepad2.dpad_right ? 0.48 : 0;
                turn = 0;
                scale = 1;
            }
            double total = Math.abs(speed) + Math.abs(turn) + Math.abs(strafe);
            if (mode == Mode.GOING) {
                //follower is driving
            } else if (total < 0.05) {
                //nothing pressed, brakes so it doesn't drift
                drivetrain.driveMotors(TeleTest.brakePower(moving.vx, 3, 0.02),
                        TeleTest.brakePower(moving.omega, 0.3, 0.1),
                        TeleTest.brakePower(moving.vy, 3, 0.02));
            } else {
                scale /= Math.max(1, total); //keeps every wheel at 1 or less so it still goes the right direction
                drivetrain.driveMotors(speed * scale, turn * scale, strafe * scale);
            }

            //one switch per press
            if (gamepad1.right_bumper && !lastRampButton) {
                rampDown = !rampDown;
            }
            lastRampButton = gamepad1.right_bumper;
            if (rampDown) {
                ramp.drop();
            } else {
                ramp.raise();
            }

            //flywheel runs the whole time, faster and more p from far
            if (gamepad2.dpad_up && !lastDpadUp) {
                velocityAdjust += 5;
            }
            if (gamepad2.dpad_down && !lastDpadDown) {
                velocityAdjust -= 5;
            }
            lastDpadUp = gamepad2.dpad_up;
            lastDpadDown = gamepad2.dpad_down;
            flywheel.setDistance(shooting ? Turret.getShotDistance(pose, moving) : Turret.getDistanceToGoal(pose));
            flywheel.setFacingBack(turret.isFacingBack()); //lower speed and p when facing back
            double targetVelocity = flywheel.getShotVelocity() + velocityAdjust;
            flywheel.update(targetVelocity, battery.getVoltage());

            //turret, the triggers drive instead while gamepad 1 is frozen
            if (gamepad2.cross && !lastCross) {
                turretLocked = !turretLocked;
            }
            lastCross = gamepad2.cross;
            double manualTurret = frozen ? 0 : gamepad2.right_trigger - gamepad2.left_trigger;
            boolean still = Math.hypot(moving.vx, moving.vy) < 3 && Math.abs(Math.toDegrees(moving.omega)) < 10;
            String turretMode;
            if (turretLocked) {
                turret.aimAtAngle(0);
                turretMode = "locked straight";
            } else if (Math.abs(manualTurret) > 0.1) {
                turret.spinTurret(manualTurret);
                turretMode = "manual";
            } else if (gamepad2.triangle && still) {
                //only the tags, no odometry, holds its aim if it can't see any
                if (turret.aimAtTag(pose)) {
                    turretMode = "limelight only";
                } else {
                    turret.holdTarget();
                    turretMode = "limelight only, no tags seen";
                }
            } else {
                //limelight aims when it sees tags, odometry fills in when it doesn't
                turret.aimWithLimelight(pose, moving);
                turretMode = "auto";
            }

            //gate is only open while shooting
            if (shooting) {
                gate.open();
            } else {
                gate.close();
            }

            if (gamepad2.square) {
                //spits everything out
                intake.runIntakeNoSensor(-1);
                transfer.runTransferNoSensor(-1);
            } else if (shooting && gate.isReady()) {
                intake.runIntakeNoSensor(Intake.intakeSpeed);
                transfer.runTransferNoSensor(Transfer.shootSpeed);
            } else if (gamepad2.left_bumper && !shooting) {
                //transfer stops from cs2, intake stops once all 4 are in
                intake.runIntakeNoSensor(full ? 0 : Intake.intakeSpeed);
                transfer.runTransfer(1);
            } else {
                intake.runIntakeNoSensor(0);
                transfer.runTransfer(0);
            }

            //counts the balls, the light keeps its color while shooting
            if (shooting) {
                transferFull = false;
                full = false;
            } else {
                if (transfer.isStopped()) {
                    transferFull = true;
                    transferTimer.reset();
                } else if (transferTimer.seconds() > 0.5) { //lost the balls for half a second
                    transferFull = false;
                    full = false;
                }
                if (!transferFull) {
                    fullTimer.reset();
                }
                if (transferFull && fullTimer.seconds() >= TeleTest.fullTime && intake.seesYellowFor(TeleTest.fullTime)) {
                    if (!full) {
                        gamepad2.rumble(100); //very short buzz, 4th ball is in
                    }
                    full = true;
                }
                color = full ? Light.green : transferFull ? Light.yellow : 0.28; //red
            }

            //red with no balls, yellow with 2, green with 4, blue with 4 but too close to shoot
            double shown = full && Math.abs(pose.x()) < 42 ? 0.611 : color;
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

            telemetry.addData("Target", targetVelocity);
            telemetry.addData("Actual", flywheel.returnVel());
            telemetry.addData("velocity adjust", velocityAdjust);
            telemetry.addData("distance", Turret.getDistanceToGoal(pose));
            telemetry.addData("mode", mode);
            telemetry.addData("ramp", rampDown ? "down" : "up");
            telemetry.addData("full", full);
            telemetry.addData("pose", "x %.1f  y %.1f  heading %.1f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("turret mode", turretMode);
            telemetry.addData("turret angle", "%.1f  target %.1f", turret.getAngle(), turret.getTargetAngle());
            telemetry.addData("limelight", turret.getLimelightStatus());
            telemetry.addData("tags seen", turret.getTagCount());
            telemetry.update();
        }
    }
}
