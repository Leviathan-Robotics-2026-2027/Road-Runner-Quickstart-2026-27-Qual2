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
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Light;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Ramp;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Transfer;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Turret;
import org.firstinspires.ftc.teamcode.pedro.Constants;

//same as AutoRedRight turned around to the opposite corner, every x and y flipped and every angle turned 180
//aim and speeds are the same as red, change them here to tune only blue
@Config
@Autonomous(name = "AutoBlueRight")
public class AutoBlueRight extends LinearOpMode {
    public static double flowerMaxTime = 4; //most seconds for the drive to a flower or the last shot
    public static double maxMoveTime = 5; //gives up on a move after this many seconds, so it can't get stuck on a wall
    public static double shortMoveTime = 1.5; //same but for the short straight moves
    public static double firstAimLeft = 3; //degrees the turret aims to the left for the first shot
    public static double crossAimLeft = 6; //degrees the turret aims to the left for the shot after the first cross
    public static double flowerAimLeft = 3; //same but for the first flower shot
    public static double preloadAimLeft = 0.5; //same but for the shots from the preload pickup spot
    public static double preloadVelocity = 1457.5; //ticks per second for the shots from the preload pickup spot
    public static double stuckSpeed = 4; //inches per second, slower than this in the corner or flower means it's stuck

    public static double leaveTime = 24.5; //seconds into auton, leaves the last pickup without 4 balls after this so it can still shoot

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
    private boolean stopWhenFull = false; //true stops the intake once it has 4 balls
    private boolean transferFull = false; //has 2 balls in the transfer
    private boolean full = false; //has 4 balls, same check as the green light in teleop
    private final ElapsedTime transferTimer = new ElapsedTime(); //since cs2 last saw the transfer full
    private final ElapsedTime fullTimer = new ElapsedTime(); //since the transfer got full
    private final ElapsedTime autoTimer = new ElapsedTime(); //since auton started
    private double leaveAt = leaveTime; //leaveTime, changes if the hive didn't tip
    private double shotChange = 0; //added to shotVelocity right now
    private double exactVelocity = 0; //used instead of shotVelocity and shotChange, 0 means off
    private boolean hardBrake = false; //true stops the robot as fast as it can and keeps it there
    private boolean crossed = false; //true after the first cross

    @Override
    public void runOpMode() {
        //aims at the blue hive, put back to red after so the red programs aren't affected
        double redGoalY = Turret.goalY;
        Turret.goalY = Math.abs(redGoalY);
        try {
            runAuton();
        } finally {
            Turret.goalY = redGoalY;
        }
    }

    private void runAuton() {
        //each path starts where the last one ends
        Pose startPose = pose(-63, 48, 90); //same as meep meep
        Pose corner = pose(-63, 65, 90); //pushes into the wall
        Pose crossMiddle = pose(-10, 41, 0); //done turning here, drives forward the rest of the way because that's faster than sideways
        Pose farSpot = pose(58, 34, 0); //slides a few inches past this, any farther hits the wall
        Pose uTurn = pose(47, 26, 0); //turning point of the u
        Pose uEnd = pose(53, 15, 0); //lined up with the flower here, straight in after
        Pose flowerSlow = pose(56.5, 15, 0); //slowest from here to the flower
        Pose firstFlowerSpot = pose(60, 15, 0); //stops about 1 inch before this
        Pose backUpSpot = pose(50, 15, 0);
        Pose middleBack = pose(0, 42, 90);
        Pose turnIn = pose(-16, 42, 90); //corner of the l starts here, no stop here
        Pose secondFlowerIn = pose(-23, 49, 90); //corner ends here, straight into the second flower after
        Pose secondFlowerSpot = pose(-23, 54.5, 90); //stops about 1 inch before this
        Pose finalShootSpot = pose(-54, 36, 0);
        Pose preloadPickup = pose(69, 66, 0); //4 balls here, past the wall so it pushes into it
        Pose parkSpot = pose(18, 58, 0);

        intakeBoard = new Intake(hardwareMap);
        transferBoard = new Transfer(hardwareMap);
        gate = new Gate(hardwareMap); //starts closed
        ramp = new Ramp(hardwareMap);
        ramp.raise(); //goes up at init, the servo holds it there
        flywheel = new Flywheel(hardwareMap);
        turret = new Turret(hardwareMap);
        turret.usePivotAtCenter(); //same angles the shots were tuned with
        turret.zeroOnce(); //turret must face robot forward the first time after turning on
        battery = hardwareMap.voltageSensor.iterator().next();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        Path cornerPickup = line(startPose, corner)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.4)); //slow into the corner

        //crosses to the other side in one move, one big curve out of the corner that slowly turns to 0
        Path firstCross = Paths.path(
                smoothSpline(corner, -75, crossMiddle, 0, 0, 0, 0.7), //starts backwards, done turning early so it can speed up sooner
                spline(crossMiddle, 0, farSpot, 0));

        //deep u into the first flower, faces 0 the whole time
        Path toFirstFlower = Paths.path(
                spline(farSpot, 180, uTurn, -90), //starts backwards
                spline(uTurn, -90, uEnd, 0) //starts slowing down here so it doesn't bounce off the flower
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.5)),
                line(uEnd, flowerSlow) //straight in, slower
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.35)),
                line(flowerSlow, firstFlowerSpot) //lower than 0.3 can stop before the flower
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.3)));
        Path backUp = line(firstFlowerSpot, backUpSpot);

        //curves back across into the second flower in one move
        Path secondFlower = Paths.path(
                smoothSpline(backUpSpot, 125, middleBack, 180, -6.1966, 0, 1), //starts steep, turns to 90 on the way
                line(middleBack, turnIn), //flat part of the l, full speed
                spline(turnIn, 180, secondFlowerIn, 90) //short corner
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.9)),
                line(secondFlowerIn, secondFlowerSpot) //straight in, slower
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.5)));

        //leaves the flower slowly, then backs up along one smooth curve like a car, ends facing 0
        Pose leaveSlow = pose(-23, 51, 90);
        Path finalShoot = Paths.path(
                line(secondFlowerSpot, leaveSlow)
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.5)),
                Paths.curve(leaveSlow.toVector2D(),
                        Vector2D.cartesian(-23, 45), //these shape the curve
                        Vector2D.cartesian(-25, 39),
                        Vector2D.cartesian(-36, 36),
                        Vector2D.cartesian(-46, 36),
                        finalShootSpot.toVector2D()).reverseTangent()
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.9)));
        Path park = line(finalShootSpot, parkSpot);
        Path toPreloadPickup = line(finalShootSpot, preloadPickup);

        //backup paths, only used if the hive didn't tip from the first shots
        Pose belowHive = pose(26, 42, 0); //3 inches lower than the first cross here, more room for the hive supports
        Pose backShotSpot = pose(-60, 42, 0); //near the start spot, same y as below the hive, 3 inches off the wall so it doesn't hit it
        Pose backSlow = pose(-48, 42, 0); //starts slowing down here
        //curves down to y = 42, then straight across, faces 0 the whole time
        Path backToStart = Paths.path(
                spline(farSpot, 150, belowHive, 180), //starts backwards
                line(belowHive, backSlow),
                line(backSlow, backShotSpot) //slower so it doesn't slide into the wall
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.4)));
        //same way back, then goes right into the first flower instead of stopping at the wall first
        //first flower is 2 inches lower than the normal auton here
        Pose lowerFlowerIn = pose(53, 17, 0);
        Pose lowerFlowerSlow = pose(56.5, 17, 0);
        Pose lowerFlowerSpot = pose(60, 17, 0);
        Path startToFlower = Paths.path(
                line(backShotSpot, belowHive),
                spline(belowHive, 0, lowerFlowerIn, 0),
                line(lowerFlowerIn, lowerFlowerSlow)
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.35)),
                line(lowerFlowerSlow, lowerFlowerSpot)
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.3)));
        Path lowerBackUp = line(lowerFlowerSpot, pose(50, 17, 0));
        //from the first flower to the preload pickup, faces 0 the whole time
        //backwards l with a 65 degree corner, steep line down to the right, then flat along the bottom wall
        Pose steepStart = pose(47.9, 21.6, 0);
        //two separate moves with a sharp corner between, as one path it got stuck at the corner
        Pose preloadCorner = pose(32.8, 54, 0);
        Path flowerToCorner = Paths.path(
                corner(pose(54, 17, 0), Vector2D.cartesian(50.1, 17), steepStart), //starts where the back up ends
                line(steepStart, preloadCorner));
        //same second flower, but starts from the preload pickup
        Path preloadToSecondFlower = Paths.path(
                smoothSpline(pose(62, 54, 0), -160, middleBack, 180, 0, 0, 1),
                line(middleBack, turnIn),
                spline(turnIn, 180, secondFlowerIn, 90)
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.9)),
                line(secondFlowerIn, secondFlowerSpot)
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.5)));

        //only used if the first shots tipped it but the ones from the left didn't tip it back
        Pose crossBackMiddle = pose(10, 42, 0); //lowest part, stays under the hive supports
        Path crossBack = Paths.path(
                spline(finalShootSpot, 0, crossBackMiddle, 0),
                spline(crossBackMiddle, 0, farSpot, 0)); //same shooting spot as after the first cross
        //same backwards l as from the first flower, same corner spot and bottom line, but about 45 degrees and one smooth spline
        //don't go under 0.9 on the curve, it can get stuck in the corner
        Pose lEnd = pose(56, 54, 0); //flat by here
        Path farToPreloads = Paths.path(
                Paths.curve(farSpot.toVector2D(),
                        Vector2D.cartesian(50, 34), //these shape the curve
                        Vector2D.cartesian(44, 40),
                        Vector2D.cartesian(18, 60),
                        Vector2D.cartesian(34, 54),
                        lEnd.toVector2D()).linear(farSpot, lEnd)
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.9)),
                line(lEnd, pose(81, 54, 0)) //far past the wall so it doesn't slow down before it
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.7)));

        //only used if the first shots didn't tip it, and the ones from the left didn't tip it back either
        //straight from the second flower back to the preload spot, one smooth spline under the hive supports
        Path flowerToPreloadSpot = Paths.path(
                line(secondFlowerSpot, leaveSlow) //straight out of the flower
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.5)),
                Paths.curve(leaveSlow.toVector2D(),
                        Vector2D.cartesian(-23, 40), //these shape the curve
                        Vector2D.cartesian(-12, 38),
                        Vector2D.cartesian(20, 44),
                        Vector2D.cartesian(45, 54),
                        Vector2D.cartesian(62, 54)).heading((curve, s) -> //turns from 90 to 0, starts and ends slow
                        Math.toRadians(90 - 90 * s * s * s * (s * (s * 6 - 15) + 10))));

        //turret turns to the first shot during init, so it's already aimed at start
        turret.addAimOffset(firstAimLeft);
        Light light = new Light(hardwareMap);
        while (opModeInInit()) {
            light.showBattery(battery.getVoltage()); //flashes pink if it's low
            turret.aimWithLimelight(startPose, Twist.zero(), false);
        }
        waitForStart();
        light.setColor(0);
        if (isStopRequested()) return;
        autoTimer.reset();

        //flywheel and turret run the whole time from here, see updateBoards
        //shoots as soon as the flywheel is up to speed
        shotChange = 27.5; //a little faster for the first shot
        flywheel.setPChange(5);
        waitForFlywheel();
        shoot();
        turret.addAimOffset(crossAimLeft - firstAimLeft); //already set for the shot after the cross, so it doesn't turn late
        flywheel.setPChange(0);
        shotChange = -12.5; //a little slower for the shot after the cross

        //drives into the corner with the intake on
        intaking = true;
        ElapsedTime cornerTimer = new ElapsedTime();
        driveNoStop(cornerPickup, 3); //slower move, so it gets more time
        pushAgain(corner, 1.5); //turns around 1.5 inches out, slides about 2.5 more
        waitFor(2.1 - cornerTimer.seconds()); //2.1 seconds for both pushes, waits here if it's done early

        //intake turns off a little into the cross
        driveNoStop(firstCross, maxMoveTime, seconds -> {
            if (seconds >= 1.5) {
                intaking = false;
            }
        });
        follower.hold(farSpot, true); //fixes its spot while the gate opens
        intaking = false;
        boolean didntTip = checkDidntTip(); //no april tag means this side can't be shot into
        if (didntTip) {
            //goes back and shoots these 4 from the start, same aim and speed as the first shot
            turret.addAimOffset(firstAimLeft - crossAimLeft);
            shotChange = 27.5;
            flywheel.setPChange(5);
            driveNoStop(backToStart, maxMoveTime);
            follower.hold(backShotSpot, true); //fixes its spot while the gate opens
            shoot(1.5);
            turret.addAimOffset(crossAimLeft - firstAimLeft);
        } else {
            shoot();
        }
        exactVelocity = 1392.5; //first flower shot
        flywheel.setPChange(-5);
        turret.addAimOffset(flowerAimLeft - crossAimLeft); //switches to the flower aim

        //intake stays on from the shot, then into the first flower
        intaking = true;
        keepIntaking = true;
        //ramp stays up until it has backed out a little, there's a wall before that
        if (didntTip) {
            driveNoStop(startToFlower, maxMoveTime, seconds -> {
                if (follower.pose().x() >= 30) { //past the hive supports
                    ramp.drop();
                }
            });
        } else {
            driveNoStop(toFirstFlower, flowerMaxTime, seconds -> {
                if (follower.pose().x() <= 54) { //starts at 58, turning point is 47
                    ramp.drop();
                }
            });
        }
        ramp.drop(); //in case the move ended early
        hardBrake = true; //stops right there so it can't bounce off the flower
        shootFour(didntTip ? 0.25 : 0); //shoots in the flower, intake never stops until it leaves
        hardBrake = false;
        keepIntaking = false;
        stopWhenFull = true; //for the last two pickups

        exactVelocity = 0;
        shotChange = 5; //a little faster for the last two shots
        flywheel.setPChange(0);
        turret.addAimOffset(-flowerAimLeft); //back to normal aim

        ElapsedTime leaveTimer = new ElapsedTime();
        driveNoStop(didntTip ? lowerBackUp : backUp, shortMoveTime, 3, seconds -> {}); //doesn't stop, goes right into the next move

        if (didntTip) {
            //gets the preloads now and shoots them from there
            exactVelocity = preloadVelocity;
            turret.addAimOffset(preloadAimLeft);
            leaveAt = 30; //never cuts the waits at the preloads and second flower short
            During raiseAndIntake = seconds -> {
                if (leaveTimer.seconds() >= 1.1) { //ramp is out of the flower
                    ramp.raise();
                    intaking = true;
                }
            };
            driveNoStop(flowerToCorner, 2.5, 3, raiseAndIntake); //turns the corner 3 inches early, slides the rest
            //flat along the bottom wall, starts from wherever it is so it can't wait at the corner
            Pose preloadIn = pose(46, 54, 0); //slow push after this
            driveNoStop(Paths.path(
                    line(pose(follower.pose().x(), 54, 0), preloadIn),
                    line(preloadIn, pose(81, 54, 0)) //far past the wall so it doesn't slow down before it
                            .with(Constants.foresightConfig.maxPathSpeed.at(0.4))), 3, raiseAndIntake);
            ramp.raise(); //in case the move ended early
            intaking = true;
            softDoubleTake(6); //back and forth once with the intake on
            follower.stop();
            waitForFull(0.5); //gives the last ball time to get in, shoots early if it has 4 balls
            keepIntaking = true; //intake stays on while it shoots too
            shoot(1.5);
            keepIntaking = false;
            exactVelocity = 0;
            turret.addAimOffset(-preloadAimLeft); //back to normal aim
        }

        //ramp goes up 1.1 seconds after leaving the flower
        //ramp drops at x = 14, intake turns on at x = 6
        driveNoStop(didntTip ? preloadToSecondFlower : secondFlower, flowerMaxTime, seconds -> {
            if (follower.pose().x() <= 6) {
                intaking = true;
            }
            if (follower.pose().x() <= 14) {
                ramp.drop();
            } else if (leaveTimer.seconds() >= 1.1) {
                ramp.raise();
            }
        });
        //in case the move ended early
        ramp.drop();
        intaking = true;
        follower.stop(); //brakes, so it doesn't push on the flower
        //leaves with 4 balls, or after 1 second
        boolean rightClosed = false; //true means the shots from the left didn't tip it back, so the right can't be shot into
        if (didntTip) {
            rightClosed = !waitAndScan(1); //looks for an april tag from the flower, saves time
        } else {
            waitForFull(1);
        }
        boolean endsLeft = didntTip && rightClosed;
        if (endsLeft) {
            exactVelocity = preloadVelocity; //same speed and aim as the preload shot
            turret.addAimOffset(preloadAimLeft);
        }

        //ramp goes up partway through the move, intake still on
        driveNoStop(endsLeft ? flowerToPreloadSpot : finalShoot, flowerMaxTime, seconds -> {
            if (follower.pose().distance(secondFlowerSpot) >= 16) { //inches away from the flower
                ramp.raise();
            }
        });
        follower.stop(); //brakes where it is, doesn't go back to fix its spot
        ramp.raise(); //in case the move ended early
        if (!didntTip) {
            rightClosed = checkDidntTip(); //looks from the shooting spot
        }
        boolean secondDidntTip = !didntTip && rightClosed;
        if (secondDidntTip) {
            //crosses back and shoots these 4 from the left, same aim and speed as after the first cross
            intaking = false;
            turret.addAimOffset(crossAimLeft);
            shotChange = -12.5;
            driveNoStop(crossBack, maxMoveTime);
            follower.hold(farSpot, true); //fixes its spot while the gate opens
            shoot();
            turret.addAimOffset(-crossAimLeft); //back to the last shot's aim and speed
            shotChange = 5;
            leaveAt = 26; //it's later than normal here, still has to get back and shoot
        } else if (endsLeft) {
            shoot(1.5); //second flower balls, from the preload spot
        } else {
            shoot(); //everything is off after
        }

        if (!didntTip) { //already got these if it didn't tip
            //picks up the last 4 balls
            if (secondDidntTip) {
                intaking = true;
                driveNoStop(farToPreloads, 4);
            } else {
                //intake turns on about 1 second before it gets there
                driveNoStop(toPreloadPickup, maxMoveTime, seconds -> {
                    if (seconds > 0.5 && follower.remainingDistance() <= 55) { //inches left
                        intaking = true;
                    }
                });
            }
            intaking = true; //in case the move ended early
            pickupPreloads();

            //back to the same shooting spot, intake still on
            //starts from where it really is, and tries again if it gets stuck, so it never shoots from the left
            do {
                driveNoStop(line(follower.pose(), finalShootSpot)
                        .with(Constants.foresightConfig.maxPathSpeed.at(1.0)), maxMoveTime);
            } while (opModeIsActive() && follower.pose().distance(finalShootSpot) > 12);
            follower.stop(); //brakes where it is, doesn't go back to fix its spot
            shoot(1.5); //everything is off after
        }

        if (!endsLeft) { //already parked there
            drive(park);
        }

        //parked, everything stops
        flywheel.update(0, battery.getVoltage());
        turret.spinTurret(0);
        intakeBoard.runIntake(0);
        transferBoard.runTransfer(0);
        gate.close();
        //brakes and keeps tracking until auton ends, so teleop starts with the right location even if it slides or gets bumped
        while (opModeIsActive()) {
            brake();
            follower.update();
            AutonEnd.save(follower.pose());
            telemetry.addData("auton ended at", "x %.1f  y %.1f  heading %.1f", follower.pose().x(), follower.pose().y(),
                    Math.toDegrees(follower.pose().heading()));
            telemetry.addData("turret angle", turret.getAngle());
            telemetry.update();
        }
    }

    //heading in degrees
    private static Pose pose(double x, double y, double heading) {
        return new Pose(x, y, Math.toRadians(heading));
    }

    //straight line, turns evenly on the way
    private static Path line(Pose start, Pose end) {
        return Paths.line(start, end).linear(start, end);
    }

    //rounded corner between two straight lines, point is where the lines would meet
    private static Path corner(Pose start, Vector2D point, Pose end) {
        return Paths.curve(start.toVector2D(), point, end.toVector2D()).linear(start, end);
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
    //turnDone is how much of the curve it turns for, 1 is all of it
    //startSwing and endSwing are the small extra turns road runner added at the ends, copied from the old auton
    private static Path smoothSpline(Pose start, double startTangent, Pose end, double endTangent, double startSwing, double endSwing, double turnDone) {
        double turn = Math.IEEEremainder(end.heading() - start.heading(), 2 * Math.PI); //shortest way
        //s goes from 0 to 1 along the curve
        return spline(start, startTangent, end, endTangent).heading((curve, along) -> {
            double s = Math.min(1, along / turnDone);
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
            //only on the last part, so slowing down in a turn can't end the whole move early
            boolean stuck = moved && follower.pathIndex() == lastPart && timer.seconds() > 0.4 && speed < stuckSpeed; //gets 0.4 seconds to speed up first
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

    //full power forward (1) or back (-1), keeps facing 0 and on the same y as the start
    //without this the side wall drags on one side and turns the robot
    private void driveStraight(double power, Pose start) {
        double turnOff = Math.IEEEremainder(-follower.pose().heading(), 2 * Math.PI); //radians, positive needs to turn left
        double turn = Math.max(-0.4, Math.min(0.4, 2 * turnOff));
        double left = Math.max(-0.2, Math.min(0.2, 0.1 * (start.y() - follower.pose().y()))); //facing 0, so left is +y
        follower.manual(power, left, turn);
    }

    //backs straight out this many inches and drives in again at full power, ends early once it has 4 balls or it's leaveAt
    //no path here, a path pushes into the side wall and can get stuck on it
    private void doubleTake(double distance) {
        Pose start = follower.pose();
        backStraight(distance, start);
        ElapsedTime timer = new ElapsedTime();
        //done once it's stopped by the wall, or after 1 second
        while (opModeIsActive() && !full && autoTimer.seconds() < leaveAt && timer.seconds() < 1 && (timer.seconds() < 0.4 || follower.twist().vx > stuckSpeed)) {
            driveStraight(1, start);
            update();
        }
    }

    //first half of the double takes, backs out this many inches at full power
    private void backStraight(double distance, Pose start) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && !full && autoTimer.seconds() < leaveAt && timer.seconds() < 0.7 && follower.pose().distance(start) < distance) {
            driveStraight(-1, start);
            update();
        }
    }

    //same as double take, but brakes right before the wall so it doesn't bounce off, then goes the rest of the way slowly
    private void softDoubleTake(double distance) {
        Pose start = follower.pose();
        backStraight(distance, start);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && !full && timer.seconds() < 1 && follower.pose().x() < start.x() - 3) { //brakes 3 inches before the wall
            driveStraight(0.6, start);
            update();
        }
        timer.reset();
        hardBrake = true;
        while (opModeIsActive() && timer.seconds() < 0.3 && Math.abs(follower.twist().vx) > stuckSpeed) {
            update();
        }
        hardBrake = false;
        timer.reset();
        //slow, done once it's stopped by the wall, or after 0.6 seconds
        while (opModeIsActive() && !full && timer.seconds() < 0.6 && (timer.seconds() < 0.3 || follower.twist().vx > stuckSpeed)) {
            driveStraight(0.4, start);
            update();
        }
    }

    //double take, turns around 6 inches out, slides about 4 more
    //does it again until it has 4 balls, or at leaveAt
    private void pickupPreloads() {
        do {
            doubleTake(6);
            follower.stop();
            waitForFull(0.75); //gives the sensors time to see the last ball
        } while (opModeIsActive() && !full && autoTimer.seconds() < leaveAt);
    }

    //looks for an april tag on this side of the hive, they only show if the last shots from the other side tipped it
    //done as soon as it sees one, didn't tip if there's none for 0.5 seconds
    //if the limelight isn't working it can't tell, so it does the normal auton
    private boolean checkDidntTip() {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < 0.5) {
            update();
            if (turret.seesGoalTag(follower.pose())) {
                return false;
            }
        }
        return turret.cameraWorks();
    }

    //backs out and pushes in again, for the corner
    private void pushAgain(Pose spot, double distance) {
        backOut(whereItStopped(spot), distance);
        driveNoStop(line(behind(spot, distance + 4.5), spot), shortMoveTime);
    }

    //corrects its spot for 0.3 seconds, then brakes, keeps everything else updated
    private void waitFor(double seconds){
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

    //shoots until cs2 has seen 4 balls go by, at least 1.5 seconds and at most 2, both plus the extra seconds
    private void shootFour(double extra) {
        intaking = false;
        shooting = true;
        transferBoard.resetBallsPassed();
        ElapsedTime timer = new ElapsedTime();
        int balls = 0;
        while (opModeIsActive() && timer.seconds() < 2 + extra && (timer.seconds() < 1.5 + extra || balls < 4)) {
            update();
            balls = transferBoard.getBallsPassed();
            telemetry.addData("first flower balls shot", balls);
            telemetry.addData("first flower seconds", timer.seconds());
            telemetry.update();
        }
        shooting = false;
    }

    //stays there until it has 4 balls, this many seconds run out, or it's leaveAt
    private void waitForFull(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && !full && timer.seconds() < seconds && autoTimer.seconds() < leaveAt) {
            update();
        }
    }

    //same but also looks for an april tag on this side, stays at least 0.5 seconds if it hasn't seen one
    //false if it never saw one, true if it did or the limelight isn't working
    private boolean waitAndScan(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        boolean sawTag = false;
        while (opModeIsActive() && timer.seconds() < seconds && (!full || (!sawTag && timer.seconds() < 0.5))) {
            update();
            sawTag = sawTag || turret.seesGoalTag(follower.pose());
        }
        return sawTag || !turret.cameraWorks();
    }

    //like teleop, cs2 has to be full first, then cs1 has to see a ball
    private void checkFull() {
        if (transferBoard.isStopped()) {
            transferFull = true;
            transferTimer.reset();
        } else if (transferTimer.seconds() > 0.5) { //lost the balls for half a second
            transferFull = false;
            full = false;
        }
        if (!transferFull) {
            fullTimer.reset();
        }
        if (transferFull && fullTimer.seconds() >= 0.3 && intakeBoard.seesYellowFor(0.3)) { //shorter than teleop so it leaves sooner
            full = true;
        }
    }

    private void update() {
        if (hardBrake) {
            brake();
        }
        follower.update();
        AutonEnd.save(follower.pose()); //saved every loop, so it works even if time runs out mid move
        updateBoards();
    }

    //pushes against the way it's moving, then the motors hold it once it's almost stopped
    private void brake() {
        Twist moving = follower.twist();
        if (Math.hypot(moving.vx, moving.vy) > 2) { //inches per second
            follower.manual(brakePower(moving.vx), brakePower(moving.vy), 0);
        } else {
            follower.stop();
        }
    }

    private static double brakePower(double velocity) {
        return Math.max(-0.6, Math.min(0.6, -0.03 * velocity)); //max 0.6 so the wheels don't slip
    }

    //shot velocity with the change for this shot
    private double shotTarget() {
        return exactVelocity > 0 ? exactVelocity : flywheel.getShotVelocity() + shotChange;
    }

    private void updateBoards() {
        flywheel.setFacingBack(turret.isFacingBack()); //lower speed and p when facing back
        flywheel.update(shotTarget(), battery.getVoltage());

        //tracks the hive on the robot's side, holds still near the middle
        Pose pose = follower.pose();
        if (Math.abs(pose.x()) <= 13) { //turret holds still in the middle
            turret.brake();
            turret.resetTagTrim(); //other side starts with a fresh limelight nudge
        } else {
            turret.aimWithLimelight(pose, follower.twist(), false); //every shot is after stopping, so it never aims ahead
        }

        //only open while shooting
        if (shooting) {
            gate.open();
        } else {
            gate.close();
        }

        if (shooting && !gate.isReady()) {
            //gate is still opening, intake doesn't stop for it in the flowers
            intakeBoard.runIntakeNoSensor(keepIntaking ? Intake.intakeSpeed : 0);
            transferBoard.runTransfer(0);
        } else if (shooting) {
            intakeBoard.runIntakeNoSensor(Intake.intakeSpeed);
            transferBoard.runTransferNoSensor(Transfer.shootSpeed);
            transferFull = false;
            full = false;
        } else if (intaking) {
            //transfer stops first, from struggling or cs2
            transferBoard.runTransfer(1);
            boolean transferStopped = transferBoard.isStalled()
                    || (Transfer.useColorSensor && transferBoard.isStopped());
            checkFull();
            //intake only listens to cs1 once the transfer has stopped
            if (stopWhenFull && full) {
                intakeBoard.runIntake(0);
            } else if (transferStopped && !keepIntaking) {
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
