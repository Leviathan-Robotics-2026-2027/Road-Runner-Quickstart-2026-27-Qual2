package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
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
//  triangle during init sets the turret's 0, only when it's facing straight, not in TeleTestDualController
//  sticks drive at full speed, right trigger slows it down
//  right bumper switches the ramp between up and down
//  square resets the location in the closest corner, same as circle on gamepad 2
//  left bumper buzzes gamepad 2 for half a second
//gamepad 2:
//  hold left bumper to intake, hold square to spit out
//  hold right bumper to shoot, gamepad 1 keeps driving but at half speed
//  hold triangle to aim with only the limelight, while the robot is still
//  dpad up and down change the flywheel speed, circle resets the location in the closest corner
@TeleOp(name = "TeleRedRight")
public class TeleRedRight extends LinearOpMode {
    //TeleTestDualController changes these
    protected boolean useAutonEnd = true; //false always starts in the corner
    protected Pose corner = new Pose(63, -63, Math.PI); //red right corner, robot faces 180

    @Override
    public void runOpMode() throws InterruptedException {
        //sends telemetry to both driver station and ftc dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Localizer localizer = Constants.createLocalizer(hardwareMap); //keeps track of where the robot is
        //starts where auton ended, or the corner if auton didn't run
        Pose autonEnd = useAutonEnd ? AutonEnd.get() : null;
        Pose startPose = autonEnd != null ? autonEnd : corner;
        localizer.setPose(startPose);
        Drivetrain drivetrain = new Drivetrain(hardwareMap);
        drivetrain.brakeMotors();
        Flywheel flywheel = new Flywheel(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);
        Gate gate = new Gate(hardwareMap); //starts closed
        Ramp ramp = new Ramp(hardwareMap);
        ramp.raise(); //goes up at init
        Turret turret = new Turret(hardwareMap);
        if (useAutonEnd) {
            turret.zeroOnce(); //keeps its angle from auton, turret must face robot forward the first time after turning on
        } else {
            turret.resetAngle(); //turret must face robot forward at init
        }
        Light light = new Light(hardwareMap);
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        boolean rampDown = false;
        double velocityAdjust = 0; //added to the flywheel speed by the gamepad 2 dpad
        boolean lastRampButton = false;
        boolean lastBuzzButton = false;
        boolean lastReset = false;
        boolean lastDpadUp = false;
        boolean lastDpadDown = false;
        boolean transferFull = false; //true once cs2 stops the transfer
        boolean full = false; //true once cs1 sees the 4th ball
        boolean readyBuzzed = false; //already buzzed for these 4 balls
        double color = 0.28; //red
        ElapsedTime fullTimer = new ElapsedTime();  //since the transfer got full
        ElapsedTime transferTimer = new ElapsedTime(); //since cs2 last saw balls
        ElapsedTime matchTimer = new ElapsedTime(); //since start
        ElapsedTime alarmTimer = new ElapsedTime(); //since the last alarm buzz

        while (opModeInInit()) {
            light.showBattery(battery.getVoltage()); //flashes pink if it's low
            if (useAutonEnd) {
                if (gamepad1.triangle) {
                    turret.zeroNow(); //only if the turret is off, turn it to face straight by hand first
                }
                localizer.update();
            }
        }
        waitForStart();
        if (isStopRequested()) return;
        //sets it again, the imu can jump during init and that would turn the whole field
        localizer.update();
        localizer.setPose(startPose);
        AutonEnd.clear(); //only used once
        matchTimer.reset();

        while (opModeIsActive()) {
            //teleop is over at 2 minutes, buzzes on and off like an alarm until it's stopped, not in TeleTestDualController
            if (useAutonEnd && matchTimer.seconds() >= 120 && alarmTimer.seconds() >= 1) {
                gamepad1.rumble(500); //half a second on, half a second off
                gamepad2.rumble(500);
                alarmTimer.reset();
            }

            //resets the location to the closest corner, push flat against both walls first
            boolean reset = gamepad1.square || gamepad2.circle;
            if (reset && !lastReset) {
                localizer.setPose(TeleTest.cornerPose(localizer.pose()));
                if (useAutonEnd) {
                    turret.fixZero(localizer.pose()); //limelight also fixes the turret's 0
                } else {
                    turret.resetTagTrim();
                }
                light.showBlue();
                gamepad1.rumble(500); //so everyone knows the reset happened
                gamepad2.rumble(500);
            }
            lastReset = reset;

            localizer.update();
            double speed = gamepad1.left_stick_y;
            double turn = gamepad1.right_stick_x;
            double strafe = gamepad1.left_stick_x;
            double sticks = Math.abs(speed) + Math.abs(turn) + Math.abs(strafe);
            Pose pose = localizer.pose();
            Twist moving = localizer.twist();

            boolean shooting = gamepad2.right_bumper;

            //drive, gamepad 1 always drives
            if (sticks < 0.05) {
                //sticks let go, brakes so it doesn't drift
                drivetrain.driveMotors(TeleTest.brakePower(moving.vx, 3, 0.02),
                        TeleTest.brakePower(moving.omega, 0.3, 0.1),
                        TeleTest.brakePower(moving.vy, 3, 0.02));
            } else {
                double topSpeed = shooting ? 0.5 : 1; //slower while shooting
                double scale = topSpeed - (topSpeed - 0.4) * gamepad1.right_trigger; //0.4 speed with the trigger all the way pressed
                scale /= Math.max(1, sticks); //keeps every wheel at 1 or less so it still goes the right direction
                drivetrain.driveMotors(speed * scale, turn * scale, strafe * scale);
            }

            //signals gamepad 2, one buzz per press
            if (gamepad1.left_bumper && !lastBuzzButton) {
                gamepad2.rumble(500);
            }
            lastBuzzButton = gamepad1.left_bumper;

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

            //flywheel runs the whole time, faster from far
            if (gamepad2.dpad_up && !lastDpadUp) {
                velocityAdjust += 5;
            }
            if (gamepad2.dpad_down && !lastDpadDown) {
                velocityAdjust -= 5;
            }
            lastDpadUp = gamepad2.dpad_up;
            lastDpadDown = gamepad2.dpad_down;
            if (TeleTest.useScaling) { //same switch as TeleTest
                flywheel.setDistance(Turret.getDistanceToGoal(pose));
                flywheel.setFacingBack(turret.isFacingBack()); //lower speed and p when facing back
                flywheel.setSideways(turret.isSideways()); //slightly lower when sideways
                flywheel.setLevelWithGoal(Math.abs(pose.y() - Turret.goalY) <= 9); //slightly lower when y is near -13
            }
            double targetVelocity = flywheel.getShotVelocity() + velocityAdjust;
            flywheel.update(targetVelocity, battery.getVoltage());

            //turret
            boolean still = Math.hypot(moving.vx, moving.vy) < 3 && Math.abs(Math.toDegrees(moving.omega)) < 10;
            if (gamepad2.triangle && still) {
                //only the tags, no odometry, holds its aim if it can't see any
                if (!turret.aimAtTag(pose)) {
                    turret.holdTarget();
                }
            } else {
                //limelight aims when it sees tags, odometry fills in when it doesn't
                turret.aimWithLimelight(pose, moving, shooting);
                //locked on but odometry was really off, fixes the location, light turns blue like a corner reset
                Pose realPose = turret.fixOdometry(pose, still);
                if (realPose != null) {
                    localizer.setPose(realPose);
                    pose = realPose;
                    light.showBlue();
                }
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

            //counts the balls, the light keeps its color while shooting until it's empty
            if (shooting) {
                transferFull = false;
                full = false;
                if (gate.isReady() && TeleTest.isEmpty(intake, transfer)) {
                    color = 0.28; //red as soon as the last ball is gone
                }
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
                color = TeleTest.ballColor(full, intake, transfer);
            }

            //two quick buzzes when it's ready to shoot, once for every 4 balls
            if (!full) {
                readyBuzzed = false;
            } else if (!readyBuzzed && turret.isLocked() && Math.abs(targetVelocity - flywheel.returnVel()) <= 20) {
                gamepad2.rumbleBlips(2);
                readyBuzzed = true;
            }

            //red with no balls, orange with 2, green with 4, orange and green flash while it's locked on, solid blue for 1 second on a corner reset
            if (useAutonEnd && matchTimer.seconds() >= 120) {
                light.setColor(1); //solid white, teleop is over, not in TeleTestDualController
            } else if (useAutonEnd && matchTimer.seconds() >= 105 && matchTimer.seconds() < 108) {
                light.setColor(matchTimer.seconds() % 0.3 < 0.15 ? 1 : 0); //flashes white for 3 seconds, 15 seconds left, not in TeleTestDualController
            } else {
                light.showBalls(color, turret.isLocked());
            }

            telemetry.addData("Target", targetVelocity);
            telemetry.addData("Actual", flywheel.returnVel());
            telemetry.addData("full", full);
            telemetry.addData("locked on", turret.isLocked());
            telemetry.addData("tags seen", turret.getTagCount());
            telemetry.update();
        }
    }
}
