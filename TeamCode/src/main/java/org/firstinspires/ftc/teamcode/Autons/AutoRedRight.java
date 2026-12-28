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

import org.firstinspires.ftc.teamcode.ProgrammingBoards.AutonEnd;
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
    public static double flowerMaxTime = 4; //most seconds for the drive to a flower or the last shot
    public static double maxMoveTime = 5; //gives up on a move after this many seconds, so it can't get stuck on a wall
    public static double shortMoveTime = 1.5; //same but for the short straight moves
    public static double firstAimLeft = 4; //degrees the turret aims to the left for the first shot
    public static double crossAimLeft = 3; //degrees the turret aims to the left for the shot after the first cross
    public static double flowerAimLeft = 3; //same but for the first flower shot
    public static double stuckSpeed = 4; //inches per second, slower than this in the corner or flower means it's stuck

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
    private boolean keepIntaking = false; //true keeps the intake on even if cs1 sees it's full
    private double shotChange = 0; //added to shotVelocity right now
    private double turretPreset = Double.NaN; //turret goes to this angle instead of aiming, NaN means it aims
    private boolean hardBrake = false; //true stops the robot as fast as it can and keeps it there
    private boolean crossed = false; //true after the first cross

    @Override
    public void runOpMode() throws InterruptedException {
        //each path starts where the last one ends
        Pose startPose = pose(63, -48, 270); //same as meep meep
        Pose corner = pose(63, -65, 270); //pushes into the wall
        Pose strafeStart = pose(40, -44, 270); //spline ends and the strafe starts here, no stop, crosses x = 0 at y = -40
        Pose farSpot = pose(-60, -34, 270);
        Pose uStart = pose(-55, -34, 240); //already turning to 180
        Pose uTurn = pose(-47, -26, 180); //turning point of the u
        Pose uEnd = pose(-55, -18, 180);
        Pose firstFlowerSpot = pose(-60, -18, 180); //stops about 1 inch before this
        Pose backUpSpot = pose(-50, -18, 180);
        Pose middleBack = pose(0, -42, 270);
        Pose turnIn = pose(16, -42, 270); //corner of the l starts here, no stop here
        Pose secondFlowerIn = pose(23, -49, 270); //corner ends here, straight into the second flower after
        Pose secondFlowerSpot = pose(23, -54.5, 270); //stops about 1 inch before this
        Pose finalShootSpot = pose(54, -36, 180);
        Pose preloadPickup = pose(-66, -66, 180); //4 balls here
        Pose parkSpot = pose(-24, -62, 180);

        intakeBoard = new Intake(hardwareMap);
        transferBoard = new Transfer(hardwareMap);
        gate = new Gate(hardwareMap); //starts closed
        ramp = new Ramp(hardwareMap);
        ramp.raise(); //goes up at init, the servo holds it there
        flywheel = new Flywheel(hardwareMap);
        turret = new Turret(hardwareMap);
        turret.resetAngle(); //turret must face robot forward at init
        battery = hardwareMap.voltageSensor.iterator().next();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        Path cornerPickup = line(startPose, corner)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.4)); //slow into the corner

        //crosses to the other side in one move, one spline then one straight strafe, never turns
        Path firstCross = Paths.path(
                spline(corner, 90, strafeStart, 174.3), //starts backwards, ends pointing right along the strafe
                line(strafeStart, farSpot));

        //deep u into the first flower, turns to 180 by the turning point
        Path toFirstFlower = Paths.path(
                smoothSpline(farSpot, 0, uStart, 0, 0, 0), //strafes away from the wall first, then turns
                smoothSpline(uStart, 0, uTurn, 90, 0, 0),
                spline(uTurn, 90, uEnd, 180) //starts slowing down here so it doesn't bounce off the flower
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.6)),
                spline(uEnd, 180, firstFlowerSpot, 180) //straight in, slower
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.3)));
        Path backUp = line(firstFlowerSpot, backUpSpot);

        //curves back across into the second flower in one move
        Path secondFlower = Paths.path(
                smoothSpline(backUpSpot, -55, middleBack, 0, -6.1966, 0), //starts steep, turns to 270 on the way
                line(middleBack, turnIn), //flat part of the l, full speed
                spline(turnIn, 0, secondFlowerIn, -90) //short corner
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.8)),
                line(secondFlowerIn, secondFlowerSpot) //straight in, slower
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.5)));

        //backs up along the curve like a car, so it never strafes, ends facing 180
        Path finalShoot = spline(secondFlowerSpot, 90, finalShootSpot, 0).reverseTangent()
                .with(Constants.foresightConfig.maxPathSpeed.at(0.85));
        Path park = line(finalShootSpot, parkSpot);
        Path toPreloadPickup = line(finalShootSpot, preloadPickup);
        Path backToShoot = line(preloadPickup, finalShootSpot)
                .with(Constants.foresightConfig.maxPathSpeed.at(1.0)); //full speed

        waitForStart();
        if (isStopRequested()) return;

        //flywheel and turret run the whole time from here, see updateBoards
        //shoots as soon as the flywheel is up to speed
        shotChange = 10; //a little faster for the first shot
        turret.addAimOffset(firstAimLeft);
        waitForFlywheel();
        shoot();
        turret.addAimOffset(-firstAimLeft); //back to normal aim
        shotChange = -10; //a little slower for the shot after the cross

        //drives into the corner with the intake on
        intaking = true;
        ElapsedTime cornerTimer = new ElapsedTime();
        driveNoStop(cornerPickup, 3); //slower move, so it gets more time
        pushAgain(corner, 1.5); //turns around 1.5 inches out, slides about 2.5 more
        waitFor(2.1 - cornerTimer.seconds()); //2.1 seconds for both pushes, waits here if it's done early

        //intake turns off a little into the cross
        turretPreset = 135; //turns on the way so it's ready to shoot, spins the long way because it can't go past 180
        drive(firstCross, seconds -> {
            if (follower.pose().x() < -35) {
                turretPreset = Double.NaN; //back to aiming
            }
            if (seconds >= 1.5) {
                intaking = false;
            }
        });
        intaking = false;
        turretPreset = Double.NaN; //in case the move ended early
        crossed = true;
        turret.addAimOffset(crossAimLeft);
        shoot();
        shotChange = -10; //a little slower for the first flower shot
        turret.addAimOffset(flowerAimLeft - crossAimLeft); //switches to the flower aim

        //intake stays on from the shot, then into the first flower
        intaking = true;
        keepIntaking = true;
        turretPreset = -160; //spins back the other way during the turn
        //ramp stays up until it's away from the wall and almost facing 180
        driveNoStop(toFirstFlower, flowerMaxTime, seconds -> {
            if (follower.pose().x() >= -54 && Math.cos(follower.pose().heading()) < -0.94) { //within 20 degrees
                ramp.drop();
            }
            if (follower.pose().y() >= -28) { //turning point is -26
                turretPreset = Double.NaN; //back to aiming
            }
        });
        turretPreset = Double.NaN; //in case the move ended early
        hardBrake = true; //stops right there so it can't bounce off the flower
        shoot(2.5); //shoots in the flower, gate open and everything on, then all off
        hardBrake = false;

        shotChange = 0; //last shot is the normal speed
        turret.addAimOffset(-flowerAimLeft); //back to normal aim

        ElapsedTime leaveTimer = new ElapsedTime();
        driveNoStop(backUp, shortMoveTime, 3, seconds -> {}); //doesn't stop, goes right into the next move

        //ramp goes up 1.1 seconds after leaving the flower
        //ramp drops at x = -14, intake turns on at x = -6
        driveNoStop(secondFlower, flowerMaxTime, seconds -> {
            if (follower.pose().x() >= -6) {
                intaking = true;
            }
            if (follower.pose().x() >= -14) {
                ramp.drop();
            } else if (leaveTimer.seconds() >= 1.1) {
                ramp.raise();
            }
        });
        //in case the move ended early
        ramp.drop();
        intaking = true;
        follower.stop(); //brakes, so it doesn't push on the flower
        waitFor(1.5); //intake still on
        keepIntaking = false;

        //ramp goes up partway through the move, intake still on
        driveNoStop(finalShoot, flowerMaxTime, seconds -> {
            if (seconds >= 1) {
                ramp.raise();
            }
        });
        follower.stop(); //brakes where it is, doesn't go back to fix its spot
        ramp.raise(); //in case the move was shorter than 1 second
        shoot(1.25); //everything is off after

        //picks up the last 4 balls, intake turns on about 0.5 seconds before it gets there
        driveNoStop(toPreloadPickup, maxMoveTime, seconds -> {
            if (seconds > 0.5 && follower.remainingDistance() <= 29) { //inches left
                intaking = true;
            }
        });
        intaking = true; //in case the move ended early
        pushAgain(preloadPickup, 3); //turns around 3 inches out, slides about 4 more

        //back to the same shooting spot, intake still on
        driveNoStop(backToShoot, maxMoveTime);
        follower.stop(); //brakes where it is, doesn't go back to fix its spot
        shoot(1.75); //everything is off after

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

    //same curve, but the turn starts and ends slow, same as splineToSplineHeading in meep meep
    //startSwing and endSwing are the small extra turns road runner added at the ends, copied from the old auton
    private static Path smoothSpline(Pose start, double startTangent, Pose end, double endTangent, double startSwing, double endSwing) {
        double turn = Math.IEEEremainder(end.heading() - start.heading(), 2 * Math.PI); //shortest way
        //s goes from 0 to 1 along the curve
        return spline(start, startTangent, end, endTangent).heading((curve, s) -> {
            double left = 1 - s;
            return start.heading()
                    + turn * s * s * s * (s * (s * 6 - 15) + 10)
                    + startSwing / 2 * s * s * left * left * left
                    + endSwing / 2 * s * s * s * left * left;
        });
    }

    //something to check every loop during a move, gets the seconds since the move started
    private interface During {
        void check(double seconds);
    }

    private void drive(Path path) {
        drive(path, maxMoveTime);
    }

    private void drive(Path path, double maxTime) {
        drive(path, maxTime, seconds -> {});
    }

    private void drive(Path path, During during) {
        drive(path, maxMoveTime, during);
    }

    //follows the path until it's done, keeps everything else updated the whole time
    private void drive(Path path, double maxTime, During during) {
        ElapsedTime timer = new ElapsedTime();
        follower.follow(path);
        while (opModeIsActive() && follower.isBusy() && timer.seconds() < maxTime) {
            during.check(timer.seconds());
            update();
        }
        follower.hold(path.endPose(), true); //gentle hold, full strength wiggles
    }

    //same as drive but doesn't settle at the end, start the next move or stop right after
    //also ends once it's pushing on a wall or the flower
    private void driveNoStop(Path path, double maxTime) {
        driveNoStop(path, maxTime, seconds -> {});
    }

    private void driveNoStop(Path path, double maxTime, During during) {
        driveNoStop(path, maxTime, 1, during); //ends 1 inch early
    }

    //endDistance is how many inches before the end of the path it stops following
    private void driveNoStop(Path path, double maxTime, double endDistance, During during) {
        ElapsedTime timer = new ElapsedTime();
        int lastPart = path.getSegments().size() - 1;
        boolean moved = false;
        follower.follow(path);
        while (opModeIsActive() && follower.following() && timer.seconds() < maxTime) {
            during.check(timer.seconds());
            update();
            //only counts the distance left along the path, so being off to the side doesn't matter
            boolean close = follower.pathIndex() == lastPart && follower.remainingDistance() < endDistance;
            //has to move along the path first, so turning around doesn't look like it's stuck
            double speed = follower.following() ? follower.tangentialVelocity() : 0;
            if (speed > stuckSpeed + 2) {
                moved = true;
            }
            boolean stuck = moved && timer.seconds() > 0.4 && speed < stuckSpeed; //gets 0.4 seconds to speed up first
            if (close || stuck) {
                return;
            }
        }
    }

    //the spot, but only as far forward as the robot really got
    private Pose whereItStopped(Pose spot) {
        Vector2D forward = Vector2D.polar(1, spot.heading());
        return behind(spot, spot.toVector2D().minus(follower.pose().toVector2D()).dot(forward));
    }

    //this many inches straight back from the spot
    private static Pose behind(Pose spot, double inches) {
        return spot.toVector2D().minus(Vector2D.polar(inches, spot.heading())).toPose(spot.heading());
    }

    //backs straight out at full speed, the next move has to start right after
    //aims 6 inches farther than it goes so it never slows down on the way out
    private void backOut(Pose from, double distance) {
        driveNoStop(line(from, behind(from, distance + 6)), 1, 6, seconds -> {});
    }

    //backs out and pushes in again, for the corner and the last 4 balls
    private void pushAgain(Pose spot, double distance) {
        backOut(whereItStopped(spot), distance);
        driveNoStop(line(behind(spot, distance + 4.5), spot), shortMoveTime);
    }

    //corrects its spot for 0.3 seconds, then brakes, keeps everything else updated
    private void waitFor(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            if (timer.seconds() >= 0.3 && !follower.idle()) { //brakes after this so it doesn't wiggle
                follower.stop();
            }
            update();
        }
    }

    //done once the flywheel stays up to speed for 0.15 seconds, or 2 seconds run out
    private void waitForFlywheel() {
        ElapsedTime waitTimer = new ElapsedTime();
        ElapsedTime readyTimer = new ElapsedTime();
        while (opModeIsActive() && readyTimer.seconds() < 0.15 && waitTimer.seconds() < 2) {
            update();
            //not at speed yet, starts the hold time over
            if (Math.abs(shotTarget() - flywheel.returnVel()) > 20) { //ticks per second off
                readyTimer.reset();
            }
        }
    }

    //opens the gate, waits for it, then runs the intake and transfer for 1 second without the color sensors, same as right bumper in flywheel test
    //gate closes and everything stops after, unless intaking is set right after
    private void shoot() {
        shoot(1);
    }

    //same but for a set number of seconds
    private void shoot(double seconds) {
        intaking = false;
        shooting = true;
        waitFor(Gate.openTime + seconds); //gate wait doesn't cut into the shot
        shooting = false;
    }

    private void update() {
        if (hardBrake) {
            //pushes against the way it's moving, then the motors hold it once it's almost stopped
            Twist moving = follower.twist();
            if (Math.hypot(moving.vx, moving.vy) > 2) { //inches per second
                follower.manual(brakePower(moving.vx), brakePower(moving.vy), 0);
            } else {
                follower.stop();
            }
        }
        follower.update();
        AutonEnd.pose = follower.pose(); //saved every loop, so it works even if time runs out mid move
        updateBoards();
    }

    private static double brakePower(double velocity) {
        return Math.max(-0.6, Math.min(0.6, -0.03 * velocity)); //max 0.6 so the wheels don't slip
    }

    //shot velocity with the change for this shot
    private double shotTarget() {
        return flywheel.getShotVelocity() + shotChange;
    }

    private void updateBoards() {
        flywheel.setFacingBack(turret.isFacingBack()); //lower speed and p when facing back
        flywheel.update(shotTarget(), battery.getVoltage());

        //tracks the hive on the robot's side, holds still near the middle
        Pose pose = follower.pose();
        if (!Double.isNaN(turretPreset)) {
            turret.aimAtAngle(turretPreset);
            turret.resetTagTrim(); //other side starts with a fresh limelight nudge
        } else if (Math.abs(pose.x()) <= 13) { //turret holds still in the middle
            turret.brake();
            turret.resetTagTrim(); //other side starts with a fresh limelight nudge
        } else if (!(shooting && crossed && turret.aimAtTag(pose))) {
            //shots after the cross lock onto the april tags, this is for everything else or no tags seen
            turret.updateTagTrim(pose, follower.twist()); //limelight nudges the odometry aim a little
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
            if (transferStopped && !keepIntaking) {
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
