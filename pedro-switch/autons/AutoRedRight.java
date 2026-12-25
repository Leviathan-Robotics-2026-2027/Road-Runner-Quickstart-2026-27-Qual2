package org.firstinspires.ftc.teamcode.Autons;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.ProgrammingBoards.Flywheel;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Gate;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Intake;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Ramp;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Transfer;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Turret;
import org.firstinspires.ftc.teamcode.pedro.Constants;

//movements from meep meep, every movement is its own path so things can go between them
@Config
@Autonomous(name = "AutoRedRight")
public class AutoRedRight extends LinearOpMode {
    public static double firstShotMaxWait = 2; //most seconds it waits for the flywheel before the first shot
    public static double readyTolerance = 20; //ticks per second off the target that counts as up to speed
    public static double readyHoldTime = 0.15; //seconds it has to stay up to speed, so passing through on the way up doesn't count
    public static double shootTime = 1; //seconds every shot takes
    public static double firstFlowerTime = 2; //seconds everything runs with the gate open at the first flower
    public static double secondFlowerTime = 2; //seconds it sits in the second flower with the intake on
    public static double rampUpTime = 1; //seconds into the final shoot move that the ramp goes up
    public static double intakeOffTime = 0.5; //seconds into the first cross that the intake turns off
    public static double maxMoveTime = 5; //gives up on a move after this many seconds, so it can't get stuck on a wall

    public static double turretOffX = 13; //turret holds still while x is between - and + this

    private Follower follower;
    private Flywheel flywheel;
    private Turret turret;
    private VoltageSensor battery;
    private Intake intakeBoard;
    private Transfer transferBoard;
    private Gate gate;
    private Ramp ramp;
    private boolean intaking = false; //true runs both with the color sensors
    private boolean shooting = false; //true opens the gate, then runs both without the color sensors
    private boolean crossed = false; //true after the first cross

    @Override
    public void runOpMode() throws InterruptedException {
        //each path starts where the last one ends
        Pose startPose = pose(63, -48, 270); //same as meep meep
        Pose corner = pose(63, -63, 270);
        Pose crossCurve = pose(45, -50, 270); //shapes the curve, no stop here
        Pose middle = pose(0, -48, 270);
        Pose farSpot = pose(-48, -24, 180);
        Pose firstFlowerSpot = pose(-56, -24, 180);
        Pose middleBack = pose(0, -42, 270);
        Pose secondFlowerSpot = pose(23, -56, 270);
        Pose finalShootSpot = pose(54, -36, 180);
        Pose parkSpot = pose(-24, -62, 180);

        intakeBoard = new Intake(hardwareMap);
        transferBoard = new Transfer(hardwareMap);
        gate = new Gate(hardwareMap); //starts closed
        ramp = new Ramp(hardwareMap);
        flywheel = new Flywheel(hardwareMap);
        turret = new Turret(hardwareMap);
        turret.resetAngle(); //turret must face robot forward at init
        battery = hardwareMap.voltageSensor.iterator().next();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        Path cornerPickup = line(startPose, corner);

        //crosses to the other side in one move
        Path firstCross = Paths.path(
                spline(corner, 90, crossCurve, 175), //starts backwards
                spline(crossCurve, 175, middle, 180),
                spline(middle, 180, farSpot, 120)); //turns to 180 on the way

        Path toFirstFlower = line(farSpot, firstFlowerSpot);
        Path backUp = line(firstFlowerSpot, farSpot);

        //curves back across into the second flower in one move
        Path secondFlower = Paths.path(
                spline(farSpot, -55, middleBack, 0), //starts steep, turns to 270 on the way
                spline(middleBack, 0, secondFlowerSpot, -70));

        Path finalShoot = spline(secondFlowerSpot, 90, finalShootSpot, 0); //backs out first, turns to 180 on the way
        Path park = line(finalShootSpot, parkSpot);

        waitForStart();
        if (isStopRequested()) return;

        //flywheel and turret run the whole time from here, see updateBoards
        //shoots as soon as the flywheel is up to speed
        waitForFlywheel();
        shoot();

        //drives into the corner with the intake on
        intaking = true;
        drive(cornerPickup);

        //leaves right away, intake turns off a little into the cross
        drive(firstCross, seconds -> {
            if (seconds >= intakeOffTime) {
                intaking = false;
            }
        });
        intaking = false;
        crossed = true;
        shoot();

        //intake stays on from the shot, then into the first flower
        intaking = true;
        ramp.drop();
        drive(toFirstFlower);
        shoot(firstFlowerTime); //gate open and everything on, then all off

        drive(backUp);
        ramp.raise();

        //everything is off until x = 0, then the ramp drops and the intake turns on
        drive(secondFlower, seconds -> {
            if (follower.pose().x() >= 0 && !intaking) {
                ramp.drop();
                intaking = true;
            }
        });
        waitFor(secondFlowerTime); //intake still on

        //ramp goes up partway through the move, intake still on
        drive(finalShoot, seconds -> {
            if (seconds >= rampUpTime) {
                ramp.raise();
            }
        });
        ramp.raise(); //in case the move was shorter than rampUpTime
        shoot(); //everything is off after

        drive(park);

        //parked, everything stops
        follower.stop();
        follower.update();
        flywheel.update(0, battery.getVoltage());
        turret.spinTurret(0);
        intakeBoard.runIntake(0);
        transferBoard.runTransfer(0);
        gate.close();
    }

    //heading in degrees
    private static Pose pose(double x, double y, double heading) {
        return new Pose(x, y, Math.toRadians(heading));
    }

    //straight line, turns evenly on the way
    private static Path line(Pose start, Pose end) {
        return Paths.line(start, end).linear(start, end);
    }

    //same curve as splineTo in meep meep, turns evenly on the way
    //tangents are the direction it's moving at the start and end, in degrees
    private static Path spline(Pose start, double startTangent, Pose end, double endTangent) {
        double step = start.distance(end) / 5;
        Vector2D out = Vector2D.polar(step, Math.toRadians(startTangent));
        Vector2D in = Vector2D.polar(step, Math.toRadians(endTangent));
        Vector2D a = start.toVector2D();
        Vector2D b = end.toVector2D();
        return Paths.curve(a, a.plus(out), a.plus(out.times(2)), b.minus(in.times(2)), b.minus(in), b)
                .linear(start, end);
    }

    //something to check every loop during a move, gets the seconds since the move started
    private interface During {
        void check(double seconds);
    }

    private void drive(Path path) {
        drive(path, seconds -> {});
    }

    //follows the path until it's done, keeps everything else updated the whole time
    private void drive(Path path, During during) {
        ElapsedTime timer = new ElapsedTime();
        follower.follow(path);
        while (opModeIsActive() && follower.isBusy() && timer.seconds() < maxMoveTime) {
            during.check(timer.seconds());
            update();
        }
    }

    //holds still but keeps everything else updated
    private void waitFor(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            update();
        }
    }

    //done once the flywheel stays up to speed for readyHoldTime, or firstShotMaxWait runs out
    private void waitForFlywheel() {
        ElapsedTime waitTimer = new ElapsedTime();
        ElapsedTime readyTimer = new ElapsedTime();
        while (opModeIsActive() && readyTimer.seconds() < readyHoldTime && waitTimer.seconds() < firstShotMaxWait) {
            update();
            //not at speed yet, starts the hold time over
            if (Math.abs(flywheel.getShotVelocity() - flywheel.returnVel()) > readyTolerance) {
                readyTimer.reset();
            }
        }
    }

    //opens the gate, waits for it, then runs the intake and transfer for shootTime without the color sensors, same as right bumper in flywheel test
    //gate closes and everything stops after, unless intaking is set right after
    private void shoot() {
        shoot(shootTime);
    }

    //same but for a set number of seconds
    private void shoot(double seconds) {
        intaking = false;
        shooting = true;
        waitFor(Gate.openTime + seconds); //gate wait doesn't cut into the shot
        shooting = false;
    }

    private void update() {
        follower.update();
        updateBoards();
    }

    private void updateBoards() {
        flywheel.setFacingBack(turret.isFacingBack()); //lower speed and p when facing back
        flywheel.update(flywheel.getShotVelocity(), battery.getVoltage());

        //tracks the hive on the robot's side, holds still near the middle
        Pose pose = follower.pose();
        if (Math.abs(pose.x()) <= turretOffX) {
            turret.brake();
        } else if (!(shooting && crossed && turret.aimAtTag(pose))) {
            //shots after the cross lock onto the april tags, this is for everything else or no tags seen
            turret.aimAtGoal(pose, Twist.zero());
        }

        //only open while shooting
        if (shooting) {
            gate.open();
        } else {
            gate.close();
        }

        if (shooting && !gate.isReady()) {
            //gate is still opening
            intakeBoard.runIntake(0);
            transferBoard.runTransfer(0);
        } else if (shooting) {
            intakeBoard.runIntakeNoSensor(Intake.intakeSpeed);
            transferBoard.runTransferNoSensor(Transfer.shootSpeed);
        } else if (intaking) {
            //transfer stops first, from struggling or cs2
            transferBoard.runTransfer(1);
            boolean transferStopped = transferBoard.isStalled()
                    || (Transfer.useColorSensor && transferBoard.isStopped());
            //intake only listens to cs1 once the transfer has stopped
            if (transferStopped) {
                intakeBoard.runIntake(1);
            } else {
                intakeBoard.runIntakeNoSensor(Intake.intakeSpeed);
            }
        } else {
            intakeBoard.runIntake(0);
            transferBoard.runTransfer(0);
        }
    }
}
