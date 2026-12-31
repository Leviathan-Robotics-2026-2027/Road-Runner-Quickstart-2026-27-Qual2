package org.firstinspires.ftc.teamcode.ProgrammingBoards;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
public class Turret {
    //edit these live in the dashboard config tab
    public static double ticksPerRev = 1059; //full rotation (360) of turret
    public static boolean encoderReversed = false; //flip if ticks go down when turning counterclockwise

    //goal position on the field in inches, field center is 0,0, same as the follower pose
    public static double goalX = -16;
    public static double goalY = -13;
    //past this x the robot aims at the other goal, mirrored to (-goalX, goalY)
    public static double sideLineX = 0;

    //turret pivot from robot center in inches, +x is robot forward, +y is robot left
    public static double turretOffsetX = -3; //turret is 3 inches behind the center
    public static double turretOffsetY = 0;

    //turret can't go past these, in degrees from robot forward (counterclockwise is positive)
    //at 180 (facing backwards) it spins all the way around to -180
    public static double minAngle = -180;
    public static double maxAngle = 180;
    public static double wrapBuffer = 15; //degrees past the limit before it spins around, stops flip-flopping at 180

    //shoot on the move, aims ahead or behind the goal so the robot's momentum carries the ball in
    public static boolean shootOnMove = true; //false aims straight at the goal
    public static double leadScale = 1.1; //1 is full correction, 0.5 is half

    //pushes against the spin when the turret should stop
    public static double brakeGain = 0.2; //percent power per degree per second
    public static double brakeMaxPower = 40; //percent power cap
    public static double brakeDeadband = 3; //degrees per second, slower than this just holds

    //limelight mount, measure these on the robot
    public static boolean cameraOnTurret = true; //false if it is bolted to the chassis
    public static double cameraYaw = 0; //degrees, counterclockwise from turret forward
    public static double cameraForward = 4; //inches ahead of the pivot, lens is 5 in from the front of an 18 in bot
    public static double cameraLeft = 0; //inches left of the pivot

    public static double maxStaleness = 250; //ms, older results get ignored

    //startup sweep that finds the start location from the tags
    public static boolean findStart = false; //false skips the sweep and uses the fixed start
    public static double sweepLimit = 170; //degrees each way

    //hive shape from the game manual, tags are on the bottom of each cell
    public static double hiveTilt = 25; //degrees the hive arm sits above level
    public static double hivePivotHeight = 43.95; //inches, floor to pivot
    public static double tagAlongArm = 14.27; //inches along the arm from pivot to tag center
    public static double tagBelowArm = 3; //inches from the arm line down to the tag

    //{tag id, y inches, side}, side is -1 for the left cell (x < 0) and 1 for the right cell (x > 0)
    //blue hive is centered at y = 12.75, red hive at y = -12.75, tags not in here are ignored
    private static final double[][] tagPositions = {
            {38, 19.25, -1}, {39, 15.5, -1}, {40, 10, -1}, {41, 6.25, -1},
            {45, 19.25, 1}, {44, 15.5, 1}, {43, 10, 1}, {42, 6.25, 1},
            {34, -6.25, -1}, {35, -10, -1}, {36, -15.5, -1}, {37, -19.25, -1},
            {33, -6.25, 1}, {32, -10, 1}, {31, -15.5, 1}, {30, -19.25, 1},
    };

    public DcMotorEx turret;
    private double targetAngle = 0;
    private double tagTrim = 0; //limelight fix for the odometry aim, only changes in aimWithLimelight
    private double lockedTrim = 0; //tagTrim from the last time the limelight was sure
    private Pose lockedPose = null; //where the robot was then
    private final double[] recentOffs = new double[5]; //last pictures with a red tag
    private int recentCount = 0;
    private final ElapsedTime recentTimer = new ElapsedTime(); //since the last one of those
    private final ElapsedTime lockTimer = new ElapsedTime(); //since the limelight was last sure
    private final ElapsedTime trimTimer = new ElapsedTime();
    private boolean smoothAim = false; //true after aimWithLimelight, softer power with damping
    private boolean onTarget = false; //only used for smoothAim
    private double stuckPower = 0; //extra power that builds up while it's off target but not moving
    private final ElapsedTime moveTimer = new ElapsedTime(); //since the last loop
    private double lastTrimTime = -1;
    private String limelightStatus = "";
    private final ElapsedTime pipelineTimer = new ElapsedTime(); //since it last tried to switch the pipeline
    private double zeroFix = 0; //degrees added to the encoder, from the limelight after a corner reset
    private Pose resetPose = null; //the corner it was reset in
    private boolean fixZeroNext = false; //true after a corner reset, until the limelight is sure
    private boolean pivotAtCenter = false; //true ignores turretOffsetX
    private double leadVelX = 0, leadVelY = 0; //robot speed on the field used to aim ahead, smoothed, 0 when not shooting
    private boolean leadReady = true; //false while the aim ahead is still catching up
    private final double[] fixX = new double[10], fixY = new double[10]; //robot locations from the tags, for fixOdometry
    private int fixCount = 0;
    private double lastFixTime = -1;
    private double aimOffset = 0; //manual aim fix, counterclockwise is positive
    private Limelight3A limelight;
    private final ElapsedTime settleTimer = new ElapsedTime();
    private final ElapsedTime lostTimer = new ElapsedTime();
    private double sweepDirection = 1;
    private boolean settling = false;
    private double lastResultTime = -1;
    private boolean seesTag = false; //last picture had a goal tag in it
    private int tagCount = 0; //goal cell tags in the last picture
    private final ElapsedTime tagAimTimer = new ElapsedTime(); //time since aimAtTag last ran
    //recent turret angles, so a late camera picture can be matched to where the turret was when it was taken
    private static final int historySize = 128;
    private final double[] historyTimes = new double[historySize]; //ms
    private final double[] historyAngles = new double[historySize];
    private int historyCount = 0;
    private int sampleCount = 0;
    private double sumX, sumY, sumSin, sumCos;

    public Turret(HardwareMap hardwareMap) {
                turret = hardwareMap.get(DcMotorEx.class, "turret");
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        //tryGet so the robot still runs with no limelight plugged in
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight != null) {
            limelight.setPollRateHz(100);
            limelight.pipelineSwitch(0);
            limelight.start();
        }
    }

    //for auton and TeleRedRight, only sets 0 the first time after the robot turns on or after resetAngle, turret must face robot forward then
    //keeps the real angle after that, so it can start pointing anywhere
    public void zeroOnce() {
        String saved = System.getProperty("turretZeroFix"); //lasts through sloth loads, gone when the robot turns off
        if (saved == null) {
            zeroNow();
        } else {
            zeroFix = Double.parseDouble(saved);
        }
    }

    //makes the current turret position count as 0 degrees, turret should face robot forward
    public void resetAngle() {
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        zeroFix = 0;
        System.clearProperty("turretZeroFix"); //the next zeroOnce starts over
    }

    //same, but zeroOnce keeps this one
    public void zeroNow() {
        resetAngle();
        setZeroFix(0);
    }

    private void setZeroFix(double degrees) {
        zeroFix = degrees;
        System.setProperty("turretZeroFix", String.valueOf(degrees));
    }

    //call after a corner reset, forgets the old limelight fix
    //the location is exact now, so the next time the limelight is sure, anything still off is the turret's 0 and gets fixed for good
    public void fixZero(Pose pose) {
        resetPose = pose;
        resetTagTrim();
        fixZeroNext = true;
    }

    //angle from the encoder, counterclockwise is positive
    private double readAngle() {
        double degrees = turret.getCurrentPosition() * 360.0 / ticksPerRev;
        return (encoderReversed ? -degrees : degrees) + zeroFix;
    }

    //positive power = counterclockwise
    public void spinTurret(double pwr) {
        turret.setPower(pwr * -0.2); //manual stick speed
    }

    //stops the turret and fights any leftover spin
    public void brake() {
        double rate = getRate();
        double power = 0;
        if (Math.abs(rate) > brakeDeadband) {
            double cap = brakeMaxPower / 100;
            power = Math.max(-cap, Math.min(cap, -brakeGain / 100 * rate));
        }
        turret.setPower(power);
    }

    //turret speed in degrees per second, counterclockwise is positive
    public double getRate() {
        double rate = turret.getVelocity() * 360.0 / ticksPerRev;
        return encoderReversed ? -rate : rate;
    }

    //turret angle in degrees from robot forward, counterclockwise is positive
    public double getAngle() {
        double degrees = readAngle();
        int i = historyCount % historySize;
        historyTimes[i] = System.currentTimeMillis();
        historyAngles[i] = degrees;
        historyCount++;
        return degrees;
    }

    //true when the turret is within 35 degrees of straight back, works for 180 and -180
    public boolean isFacingBack() {
        double degrees = Math.abs(readAngle()) % 360;
        return Math.abs(degrees - 180) <= 35;
    }

    //true when the turret is within 35 degrees of straight left or right
    public boolean isSideways() {
        double degrees = Math.abs(readAngle()) % 180;
        return Math.abs(degrees - 90) < 35;
    }

    //turret angle at an earlier time in ms, from the saved history
    private double angleAt(double timeMs) {
        int saved = Math.min(historyCount, historySize);
        double newerTime = 0;
        double newerAngle = 0;
        for (int k = 1; k <= saved; k++) {
            int i = ((historyCount - k) % historySize + historySize) % historySize;
            if (historyTimes[i] <= timeMs) {
                if (k == 1) {
                    return historyAngles[i];
                }
                //blend between the two saved angles around that time
                double span = newerTime - historyTimes[i];
                double t = span > 0 ? (timeMs - historyTimes[i]) / span : 0;
                return historyAngles[i] + t * (newerAngle - historyAngles[i]);
            }
            newerTime = historyTimes[i];
            newerAngle = historyAngles[i];
        }
        //older than the history, use the oldest saved angle
        return newerAngle;
    }

    //positive direction = counterclockwise
    public void adjustAim(double direction) {
        aimOffset += direction * 1.5; //degrees per dpad press
    }

    //moves the aim by this many degrees, counterclockwise is positive
    public void addAimOffset(double degrees) {
        aimOffset += degrees;
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    //goal cell tags in the last picture tag aim used
    public int getTagCount() {
        return seesTag ? tagCount : 0;
    }

    //true if a limelight is plugged in and named "limelight"
    public boolean hasLimelight() {
        return limelight != null;
    }

    //goal x for whichever side the robot is on
    public static double getGoalX(Pose pose) {
        if (pose.x() > sideLineX) {
            return -goalX;
        }
        return goalX;
    }

    //true when the robot is under the goal
    public static boolean inDeadzone(Pose pose) {
        double x = pose.x();
        double y = pose.y();
        return x >= -16 && x <= 16 && y >= -13 && y <= 13; //under the goal, in field inches
    }

    //straight line distance from the robot center to the goal in inches, same as the tested flywheel speeds use
    public static double getDistanceToGoal(Pose pose) {
        return Math.hypot(getGoalX(pose) - pose.x(), goalY - pose.y());
    }

    //aims like the turret is at the robot center, the auton angles were tuned that way
    public void usePivotAtCenter() {
        pivotAtCenter = true;
    }

    private double offsetX() {
        return pivotAtCenter ? 0 : turretOffsetX;
    }

    //inches {x, y} on the field from the turret to where it should aim
    //the ball keeps the robot's speed, so while moving this is ahead of or behind the goal
    private double[] aimPoint(Pose pose, double velX, double velY) {
        double cos = Math.cos(pose.heading());
        double sin = Math.sin(pose.heading());
        double dx = getGoalX(pose) - (pose.x() + offsetX() * cos - turretOffsetY * sin);
        double dy = goalY - (pose.y() + offsetX() * sin + turretOffsetY * cos);
        if (!shootOnMove) {
            return new double[] {dx, dy};
        }

        //run twice so the flight time matches the moved aim point
        double aimDx = dx;
        double aimDy = dy;
        for (int i = 0; i < 2; i++) {
            double flightTime = Math.hypot(aimDx, aimDy) / 100; //ball flies 100 inches per second flat, lower aims further ahead
            aimDx = dx - velX * flightTime * leadScale;
            aimDy = dy - velY * flightTime * leadScale;
        }
        //never aims more than 15 inches off the goal, the other color's hive is 26 inches away
        double lead = Math.hypot(aimDx - dx, aimDy - dy);
        double keep = lead > 15 ? 15 / lead : 1;
        return new double[] {dx + (aimDx - dx) * keep, dy + (aimDy - dy) * keep};
    }

    //distance to the goal for the flywheel while shooting on the move, longer when driving away, shorter when driving closer
    public double getMovingDistance(Pose pose) {
        double[] ahead = aimPoint(pose, leadVelX, leadVelY);
        double[] straight = aimPoint(pose, 0, 0);
        return getDistanceToGoal(pose) + Math.hypot(ahead[0], ahead[1]) - Math.hypot(straight[0], straight[1]);
    }

    //glides the aim ahead in and out, so the turret doesn't jump when shooting starts or shake when the speed reading does
    private void updateLead(Pose pose, Twist robotVel, boolean shooting, double dt) {
        double cos = Math.cos(pose.heading());
        double sin = Math.sin(pose.heading());
        double goX = shooting ? robotVel.vx * cos - robotVel.vy * sin : 0;
        double goY = shooting ? robotVel.vx * sin + robotVel.vy * cos : 0;
        double follow = 1 - Math.exp(-dt / 0.1); //0.1 seconds behind, higher is smoother but slower
        leadVelX += follow * (goX - leadVelX);
        leadVelY += follow * (goY - leadVelY);
        leadReady = Math.hypot(goX - leadVelX, goY - leadVelY) < 8; //inches per second
    }

    //true when the turret is within 4 degrees and done turning to the shoot on the move angle
    public boolean aimReady() {
        return leadReady && Math.abs(targetAngle - getAngle()) < 4;
    }

    //returns the pose the april tags say, or null if no good tags are seen
    //2+ tags from one cluster give x, y and heading, 1 tag gives only x and y
    public Pose poseFromTags(Pose pose, Twist robotVel) {
        if (limelight == null) {
            return null;
        }

        //camera blur and lag make readings bad while spinning fast
        double turretRate = cameraOnTurret ? getRate() : 0;
        if (Math.abs(Math.toDegrees(robotVel.omega) + turretRate) > 20) { //degrees per second, spinning too fast
            return null;
        }

        LLResult result = limelight.getLatestResult();
        if (!hasTags(result)) {
            return null;
        }

        //only use each camera reading once
        if (result.getTimestamp() == lastResultTime) {
            return null;
        }
        lastResultTime = result.getTimestamp();

        //2+ tags give the heading too, so the whole pose comes from the camera
        double[] solved = solveStart(result);
        if (solved != null) {
            return new Pose(solved[0], solved[1], solved[2]);
        }

        //1 tag can't give the heading, keep that from odometry
        double heading = pose.heading();
        double sumX = 0;
        double sumY = 0;
        int count = 0;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            double[] tagPosition = findTag(tag.getFiducialId());
            if (tagPosition == null) {
                continue;
            }
            double[] robotPosition = closestRobotPosition(pose, tagPosition, tag.getTargetXDegrees(), tag.getTargetYDegrees());
            if (robotPosition != null) {
                sumX += robotPosition[0];
                sumY += robotPosition[1];
                count++;
            }
        }
        if (count == 0) {
            return null;
        }

        return new Pose(sumX / count, sumY / count, heading);
    }

    private double[] findTag(int id) {
        for (double[] tagPosition : tagPositions) {
            if ((int) tagPosition[0] == id) {
                return tagPosition;
            }
        }
        return null;
    }

    //each cell can be tipped up or down, try both and keep the answer closest to the odometry
    private double[] closestRobotPosition(Pose pose, double[] tagPosition, double tx, double ty) {
        double heading = pose.heading();
        double[] best = null;
        double bestDistance = Double.MAX_VALUE;
        for (int tip = -1; tip <= 1; tip += 2) {
            //tip 1 is the raised cell, -1 is the lowered cell
            double tagX = tagPosition[2] * tagDistanceFromCenter(tip);
            double[] candidate = robotFromTag(tagX, tagPosition[1], tagHeight(tip), tx, ty, heading);
            if (candidate != null) {
                double distance = Math.hypot(candidate[0] - pose.x(), candidate[1] - pose.y());
                if (distance < bestDistance) {
                    bestDistance = distance;
                    best = candidate;
                }
            }
        }
        return best;
    }

    //works backwards from where the tag is in the picture to where the robot center is
    private double[] robotFromTag(double tagX, double tagY, double tagHeight, double tx, double ty, double heading) {
        double[] ray = tagFromCamera(tagHeight, tx, ty);
        if (ray == null) {
            return null;
        }
        double forward = ray[0];
        double left = ray[1];

        //turn the camera numbers into field numbers
        double mountAngle = cameraOnTurret ? heading + Math.toRadians(getAngle()) : heading;
        double cameraAngle = mountAngle + Math.toRadians(cameraYaw);
        double cameraX = tagX - (forward * Math.cos(cameraAngle) - left * Math.sin(cameraAngle));
        double cameraY = tagY - (forward * Math.sin(cameraAngle) + left * Math.cos(cameraAngle));

        return robotFromCamera(cameraX, cameraY, mountAngle, heading);
    }

    //where the tag is from the camera, inches {forward, left} along the floor
    private double[] tagFromCamera(double tagHeight, double tx, double ty) {
        //line from the camera to the tag, tilted by the camera pitch
        double pitch = Math.toRadians(45); //degrees tilted up from level
        double tanX = Math.tan(Math.toRadians(tx));
        double tanY = Math.tan(Math.toRadians(ty));
        double forward = Math.cos(pitch) - tanY * Math.sin(pitch);
        double up = Math.sin(pitch) + tanY * Math.cos(pitch);
        double left = -tanX;

        //stretch the line until it reaches the tag height
        double rise = tagHeight - 16.5; //camera height, floor to lens
        if (up * rise <= 0) {
            return null; //line never reaches the tag, bad reading
        }
        double scale = rise / up;
        if (forward * scale <= 0) {
            return null;
        }
        return new double[] {forward * scale, left * scale};
    }

    //take off the camera mount to get the robot center
    private double[] robotFromCamera(double cameraX, double cameraY, double mountAngle, double heading) {
        double robotX = cameraX - cameraForward * Math.cos(mountAngle) + cameraLeft * Math.sin(mountAngle);
        double robotY = cameraY - cameraForward * Math.sin(mountAngle) - cameraLeft * Math.cos(mountAngle);
        if (cameraOnTurret) {
            robotX -= offsetX() * Math.cos(heading) - turretOffsetY * Math.sin(heading);
            robotY -= offsetX() * Math.sin(heading) + turretOffsetY * Math.cos(heading);
        }

        //off the field means a bad reading
        if (Math.abs(robotX) > 72 || Math.abs(robotY) > 72) {
            return null;
        }
        return new double[] {robotX, robotY};
    }

    //tip 1 is the raised cell, -1 is the lowered cell
    private double tagDistanceFromCenter(int tip) {
        double tilt = Math.toRadians(hiveTilt);
        return tagAlongArm * Math.cos(tilt) + tip * tagBelowArm * Math.sin(tilt);
    }

    //tag height with the cell level, used when it doesn't matter which way the cell is tipped
    private double levelTagHeight() {
        return hivePivotHeight - tagBelowArm * Math.cos(Math.toRadians(hiveTilt));
    }

    private double tagHeight(int tip) {
        double tilt = Math.toRadians(hiveTilt);
        return hivePivotHeight + tip * tagAlongArm * Math.sin(tilt) - tagBelowArm * Math.cos(tilt);
    }

    //true if the sweep can run
    public boolean canFindStart() {
        return findStart && limelight != null;
    }

    //call every loop at the start, sweeps until it sees tags then returns the start pose, null until done
    public Pose findStartPose() {
        LLResult result = limelight.getLatestResult();
        boolean fresh = hasTags(result);
        double[] solved = fresh ? solveStart(result) : null;

        if (!settling) {
            if (solved == null) {
                sweep();
                return null;
            }
            brake();
            settling = true;
            settleTimer.reset();
            sampleCount = 0;
            sumX = sumY = sumSin = sumCos = 0;
            return null;
        }

        if (settleTimer.seconds() < 0.3) { //stops shaking first
            brake();
            lostTimer.reset();
            return null;
        }

        //camera lost the tags, go back to sweeping
        if (solved == null) {
            if (lostTimer.seconds() > 1) { //no good read, sweeps again
                settling = false;
            }
            return null;
        }
        lostTimer.reset();

        if (result.getTimestamp() == lastResultTime) {
            return null;
        }
        lastResultTime = result.getTimestamp();
        sumX += solved[0];
        sumY += solved[1];
        sumSin += Math.sin(solved[2]);
        sumCos += Math.cos(solved[2]);
        sampleCount++;
        if (sampleCount < 10) { //readings averaged together
            return null;
        }

        settling = false;
        return new Pose(sumX / sampleCount, sumY / sampleCount, Math.atan2(sumSin, sumCos));
    }

    private void sweep() {
        double angle = getAngle();
        if (angle >= sweepLimit) {
            sweepDirection = -1;
        } else if (angle <= -sweepLimit) {
            sweepDirection = 1;
        }
        turret.setPower(sweepDirection * 12 / 100); //12 percent power
    }

    //finds {x, y, heading} from the tags in one cluster, needs at least 2 tags
    private double[] solveStart(LLResult result) {
        int[] counts = new int[4];
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            double[] tagPosition = findTag(tag.getFiducialId());
            if (tagPosition != null) {
                counts[clusterOf(tagPosition)]++;
            }
        }
        int cluster = 0;
        for (int i = 1; i < counts.length; i++) {
            if (counts[i] > counts[cluster]) {
                cluster = i;
            }
        }
        if (counts[cluster] < 2) {
            return null;
        }

        //the tag spacing only fits for the right tip, so keep the better one
        double[] up = solveCluster(result, cluster, 1);
        double[] down = solveCluster(result, cluster, -1);
        double[] best = up;
        if (up == null || (down != null && down[3] < up[3])) {
            best = down;
        }
        if (best == null || best[3] > 3) { //inches, bad tag fit
            return null;
        }
        return best;
    }

    private int clusterOf(double[] tagPosition) {
        return (tagPosition[1] < 0 ? 0 : 2) + (tagPosition[2] > 0 ? 1 : 0);
    }

    //lines up where the camera sees the tags with where they are on the field, returns {x, y, heading, error}
    private double[] solveCluster(LLResult result, int cluster, int tip) {
        java.util.List<double[]> points = new java.util.ArrayList<>(); //{field x, field y, forward, left}
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            double[] tagPosition = findTag(tag.getFiducialId());
            if (tagPosition == null || clusterOf(tagPosition) != cluster) {
                continue;
            }
            double[] ray = tagFromCamera(tagHeight(tip), tag.getTargetXDegrees(), tag.getTargetYDegrees());
            if (ray == null) {
                return null;
            }
            points.add(new double[] {tagPosition[2] * tagDistanceFromCenter(tip), tagPosition[1], ray[0], ray[1]});
        }

        double[] mean = new double[4];
        for (double[] point : points) {
            for (int i = 0; i < 4; i++) {
                mean[i] += point[i] / points.size();
            }
        }

        double cross = 0;
        double dot = 0;
        for (double[] point : points) {
            double fieldX = point[0] - mean[0];
            double fieldY = point[1] - mean[1];
            double forward = point[2] - mean[2];
            double left = point[3] - mean[3];
            cross += forward * fieldY - left * fieldX;
            dot += forward * fieldX + left * fieldY;
        }
        double cameraAngle = Math.atan2(cross, dot);
        double cos = Math.cos(cameraAngle);
        double sin = Math.sin(cameraAngle);

        double squaredError = 0;
        for (double[] point : points) {
            double forward = point[2] - mean[2];
            double left = point[3] - mean[3];
            double errorX = point[0] - mean[0] - (forward * cos - left * sin);
            double errorY = point[1] - mean[1] - (forward * sin + left * cos);
            squaredError += errorX * errorX + errorY * errorY;
        }

        double cameraX = mean[0] - (mean[2] * cos - mean[3] * sin);
        double cameraY = mean[1] - (mean[2] * sin + mean[3] * cos);
        double mountAngle = cameraAngle - Math.toRadians(cameraYaw);
        double heading = cameraOnTurret ? mountAngle - Math.toRadians(getAngle()) : mountAngle;
        double[] robot = robotFromCamera(cameraX, cameraY, mountAngle, heading);
        if (robot == null) {
            return null;
        }
        return new double[] {robot[0], robot[1], heading, Math.sqrt(squaredError / points.size())};
    }

    //aims ahead or behind the goal to make up for the robot's speed, see updateLead
    private void aimAtGoal(Pose pose, Twist robotVel) {
        //under the goal, just hold still
        if (inDeadzone(pose)) {
            brake();
            return;
        }

        double heading = pose.heading();
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);

        //robot velocity on the field
        double fieldVelX = robotVel.vx * cos - robotVel.vy * sin;
        double fieldVelY = robotVel.vx * sin + robotVel.vy * cos;

        double[] aim = aimPoint(pose, leadVelX, leadVelY);
        double dx = aim[0];
        double dy = aim[1];
        double distSq = dx * dx + dy * dy;
        if (distSq < 1) {
            brake(); //holds still instead of coasting
            return;
        }

        //angle to the goal on the field, minus where the robot faces, gives the turret angle
        double fieldAngle = Math.atan2(dy, dx);
        double currentAngle = getAngle();
        targetAngle = pickReachableAngle(Math.toDegrees(fieldAngle - heading) + aimOffset + tagTrim, currentAngle);

        //how fast the turret needs to turn to stay on target, from the robot moving and turning
        double goalAngleRate = (dy * fieldVelX - dx * fieldVelY) / distSq;
        double turretRate = Math.toDegrees(goalAngleRate - robotVel.omega);

        moveToTarget(currentAngle, turretRate);
    }

    //true if the limelight is sending new pictures on the right pipeline, even with no tags in them
    public boolean cameraWorks() {
        if (limelight == null) {
            return false;
        }
        LLResult result = limelight.getLatestResult();
        return result != null && result.getStaleness() <= maxStaleness && result.getPipelineIndex() == 0;
    }

    //true if the camera sees any tag on the goal cell, a tipped cell hides its tags
    public boolean seesGoalTag(Pose pose) {
        if (limelight == null) {
            return false;
        }
        LLResult result = limelight.getLatestResult();
        if (!hasTags(result)) {
            return false;
        }
        int side = pose.x() > sideLineX ? 1 : -1;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            double[] tagPosition = findTag(tag.getFiducialId());
            if (tagPosition != null && (int) tagPosition[2] == side
                    && Math.signum(tagPosition[1]) == Math.signum(goalY)) {
                return true;
            }
        }
        return false;
    }

    //call every loop, turns the turret straight at the goal cell's april tags
    //returns false when it can't see any tags on that cell
    public boolean aimAtTag(Pose pose) {
        return aimAtTag(pose.x() > sideLineX ? 1 : -1, pose.heading(), true);
    }

    //same but with no odometry, aims at whichever cell of this alliance's hive it sees the most tags on
    public boolean aimAtTag() {
        int side = sideWithTags();
        return side != 0 && aimAtTag(side, 0, false);
    }

    //1 for the right cell, -1 for the left cell, 0 if no tags are seen on this alliance's hive
    private int sideWithTags() {
        LLResult result = limelight == null ? null : limelight.getLatestResult();
        if (!hasTags(result)) {
            return 0;
        }
        int left = 0;
        int right = 0;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            double[] tagPosition = findTag(tag.getFiducialId());
            if (tagPosition == null || Math.signum(tagPosition[1]) != Math.signum(goalY)) {
                continue;
            }
            if (tagPosition[2] > 0) {
                right++;
            } else {
                left++;
            }
        }
        if (left == 0 && right == 0) {
            return 0;
        }
        return right > left ? 1 : -1;
    }

    //heading is only used when knowsHeading is true
    private boolean aimAtTag(int side, double heading, boolean knowsHeading) {
        if (limelight == null) {
            return false;
        }
        double currentAngle = getAngle();
        boolean justStarted = tagAimTimer.seconds() > 0.2;
        tagAimTimer.reset();

        LLResult result = limelight.getLatestResult();
        if (!hasTags(result)) {
            return false;
        }

        //only pick a new target on a new picture
        if (result.getTimestamp() != lastResultTime || justStarted) {
            lastResultTime = result.getTimestamp();

            double tagAngle = angleFromTags(result, side, heading, knowsHeading);
            if (!seesTag) {
                return false;
            }

            double newTarget = tagAngle + aimOffset;
            if (justStarted) {
                targetAngle = newTarget;
            } else {
                targetAngle += 0.5 * (newTarget - targetAngle); //1 jumps right to it
            }
            targetAngle = pickReachableAngle(targetAngle, currentAngle);
        }

        if (!seesTag) {
            return false;
        }
        if (Math.abs(targetAngle - currentAngle) < 3) {
            lockTimer.reset();
        }
        moveToTarget(currentAngle, 0);
        return true;
    }

    //degrees to the right from where the camera faces to the tag, along the floor
    //the camera is tilted up, so this is more than the limelight's tx when the tag is off center
    private static double turnToTag(double tx, double ty) {
        double pitch = Math.toRadians(45); //degrees tilted up from level
        return Math.toDegrees(Math.atan2(Math.tan(Math.toRadians(tx)),
                Math.cos(pitch) - Math.tan(Math.toRadians(ty)) * Math.sin(pitch)));
    }

    //turret angle that points at the cell center using the tags in this picture, NaN if there are none
    private double angleFromTags(LLResult result, int side, double heading, boolean knowsHeading) {
        //the picture is a little old, so use where the turret was when it was taken
        double captureTime = result.getControlHubTimeStamp() - result.getCaptureLatency()
                - result.getTargetingLatency() - result.getParseLatency();
        double angleThen = angleAt(captureTime);

        //only use the cell we're shooting at, so tags on the other cell don't pull the aim
        //goalY is negative for red, so blue tags are never used
        double centerY = Math.signum(goalY) * 12.75; //center of all 4 tags, same as the center of the middle 2
        //camera direction on the field when the picture was taken
        double cameraAngle = heading
                + (cameraOnTurret ? Math.toRadians(angleThen) : 0) + Math.toRadians(cameraYaw);
        if (!knowsHeading) {
            //guesses it's looking straight at the cell, only matters when 1 tag is seen
            cameraAngle = side > 0 ? Math.PI : 0;
        }
        int n = 0;
        int centers = 0;
        double sumOffset = 0, sumTx = 0, sumOffsetSq = 0, sumOffsetTx = 0;
        double sumForward = 0, sumLeft = 0;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            double[] tagPosition = findTag(tag.getFiducialId());
            if (tagPosition == null || (int) tagPosition[2] != side
                    || Math.signum(tagPosition[1]) != Math.signum(goalY)) {
                continue;
            }
            double offset = tagPosition[1] - centerY;
            double tx = tag.getTargetXDegrees();
            double turn = turnToTag(tx, tag.getTargetYDegrees());
            n++;
            sumOffset += offset;
            sumTx += turn;
            sumOffsetSq += offset * offset;
            sumOffsetTx += offset * turn;

            //where this tag is from the camera, then slide along the hive to the cell center
            //works with just one tag in view
            double[] seen = tagFromCamera(levelTagHeight(), tx, tag.getTargetYDegrees());
            if (seen != null) {
                double toCenter = -offset; //field inches along y from this tag to the center
                sumForward += seen[0] + toCenter * Math.sin(cameraAngle);
                sumLeft += seen[1] + toCenter * Math.cos(cameraAngle);
                centers++;
            }
        }
        tagCount = n;
        seesTag = n > 0;
        if (!seesTag) {
            return Double.NaN;
        }

        double centerTx = sumTx / n; //degrees the turret has to turn right
        double denominator = n * sumOffsetSq - sumOffset * sumOffset;
        if (n >= 2 && Math.abs(denominator) > 1e-6) {
            //2+ tags: line through them in the picture, read at the cell center, only uses the picture
            double slope = (n * sumOffsetTx - sumOffset * sumTx) / denominator;
            centerTx = (sumTx - slope * sumOffset) / n;
        } else if (centers > 0) {
            //1 tag: slides from that tag over to the cell center using how far away it is
            centerTx = -Math.toDegrees(Math.atan2(sumLeft / centers, sumForward / centers));
        }

        //tx is positive when the tags are right of center, the turret is positive counterclockwise
        return angleThen + cameraYaw - centerTx;
    }

    //call every loop, keeps the turret on the hive the whole time so it's already aimed when the robot stops
    //limelight decides the aim whenever it's sure, odometry only keeps it steady between pictures
    //odometry aims when it's not sure or sees no tags
    //only aims ahead for the robot's speed while shooting, or it would have to swing back after stopping
    public void aimWithLimelight(Pose pose, Twist robotVel, boolean shooting) {
        smoothAim = true;
        double dt = Math.min(0.1, trimTimer.seconds());
        trimTimer.reset();
        boolean moving = Math.hypot(robotVel.vx, robotVel.vy) > 3 || Math.abs(Math.toDegrees(robotVel.omega)) > 10;
        boolean onTheMove = shooting && moving; //pictures are shakier while driving, so it's less picky and the limelight keeps aiming
        double off = tagError(pose, robotVel, onTheMove ? 150 : 100);
        if (!Double.isNaN(off)) {
            if (recentTimer.seconds() > 0.25) {
                recentCount = 0; //tags were gone for a bit, starts over
            }
            if (recentCount > 0) { //keeps it from jumping between 180 and -180
                off -= 360 * Math.round((off - recentOffs[(recentCount - 1) % recentOffs.length]) / 360);
            }
            recentTimer.reset();
            recentOffs[recentCount % recentOffs.length] = off;
            recentCount++;
        }

        double average = sureAverage(onTheMove ? 4 : 1.5);
        if (fixZeroNext && pose.distance(resetPose) > 6) {
            fixZeroNext = false; //drove away before the limelight was sure, location isn't exact anymore
        }
        if (fixZeroNext && !moving && !Double.isNaN(average)) {
            fixZeroNext = false;
            setZeroFix(zeroFix - average);
            for (int i = 0; i < historySize; i++) {
                historyAngles[i] -= average; //old angles had the same mistake
            }
            resetTagTrim();
            average = Double.NaN; //waits for new pictures
        }
        if (!Double.isNaN(average)) {
            if (Math.abs(targetAngle - getAngle()) < 3) { //the turret also has to be pointing there
                lockTimer.reset();
            }
            limelightStatus = String.format("%s with %d tags", moving ? "TRACKING" : "LOCKED", tagCount);
            if (moving) {
                tagTrim += Math.min(1, 12 * dt) * (average - tagTrim); //glides so it stays smooth, higher is faster
            } else if (Math.abs(average - tagTrim) > 0.5) {
                tagTrim = average; //jumps right to it, then ignores small changes so it can't shake
            }
            lockedTrim = tagTrim;
            lockedPose = pose;
        } else {
            //odometry aims, pictures it's not sure about can't move the turret
            //the last fix only fits near where it was made, so it fades out over the next 36 inches of driving
            double keep = lockedPose == null ? 0 : Math.max(0, 1 - pose.distance(lockedPose) / 36);
            tagTrim += Math.min(1, 6 * dt) * (lockedTrim * keep - tagTrim);
        }
        updateLead(pose, robotVel, shooting, dt);
        aimAtGoal(pose, robotVel);
    }

    //call every loop after aimWithLimelight, gives the real location if odometry is really off, null if it's fine
    //only when it's locked on, not moving, and the limelight had to turn the turret 10 or more degrees away from where odometry aimed
    //only fixes x and y, the heading comes from the imu
    public Pose fixOdometry(Pose pose, boolean still) {
        if (!still || !isLocked() || fixZeroNext || Math.abs(tagTrim) < 10 || getTagCount() < 3) {
            fixCount = 0;
            return null;
        }
        LLResult result = limelight.getLatestResult();
        if (!hasTags(result) || lastTrimTime == lastFixTime) { //lastTrimTime is the newest picture
            return null;
        }
        lastFixTime = lastTrimTime;
        double[] solved = solveStart(result);
        if (solved == null) {
            return null;
        }
        fixX[fixCount] = solved[0];
        fixY[fixCount] = solved[1];
        fixCount++;
        if (fixCount < fixX.length) {
            return null;
        }
        fixCount = 0; //starts over if this one isn't good enough

        double[] sortedX = fixX.clone();
        double[] sortedY = fixY.clone();
        java.util.Arrays.sort(sortedX);
        java.util.Arrays.sort(sortedY);
        //pictures have to agree within 4 inches, ignores the highest and lowest one
        if (sortedX[8] - sortedX[1] > 4 || sortedY[8] - sortedY[1] > 4) {
            return null;
        }
        Pose real = new Pose(sortedX[5], sortedY[5], pose.heading());
        if (real.distance(pose) < 6 || inDeadzone(real)) {
            return null; //location is fine, something else is off
        }
        //the new location has to explain most of the turn, or the turret's 0 is what's off and not odometry
        double newTrim = tagTrim + goalDirection(pose) - goalDirection(real);
        newTrim -= 360 * Math.round(newTrim / 360);
        if (Math.abs(newTrim) > Math.abs(tagTrim) / 2) {
            return null;
        }
        resetTagTrim();
        tagTrim = newTrim; //keeps the turret pointing at the same spot
        lockedTrim = newTrim;
        lockedPose = real;
        return real;
    }

    //degrees on the field from the turret to the goal
    private double goalDirection(Pose pose) {
        double[] aim = aimPoint(pose, 0, 0);
        return Math.toDegrees(Math.atan2(aim[1], aim[0]));
    }

    //true while the limelight is locked on the tags and the turret is within 3 degrees, turns on right away
    //only turns off after 0.5 seconds without a lock, so the light doesn't flicker
    public boolean isLocked() {
        return lockTimer.seconds() < 0.5;
    }

    //average of the pictures that agree, NaN when it's not sure
    //sure means 3 of the last 5 pictures are within this many degrees of the middle one, so 1 bad picture doesn't matter
    //the first 2 pictures are enough if they agree within 1 degree and have 2 or more tags
    private double sureAverage(double degrees) {
        if (recentCount < 2 || recentTimer.seconds() > 0.25) {
            return Double.NaN;
        }
        double[] sorted = java.util.Arrays.copyOf(recentOffs, Math.min(recentCount, recentOffs.length));
        java.util.Arrays.sort(sorted);
        if (sorted.length == 2) {
            return tagCount >= 2 && sorted[1] - sorted[0] < 1 ? (sorted[0] + sorted[1]) / 2.0 : Double.NaN;
        }
        double middle = sorted[sorted.length / 2];
        double sum = 0;
        int agree = 0;
        for (double off : sorted) {
            if (Math.abs(off - middle) <= degrees) {
                sum += off;
                agree++;
            }
        }
        return agree >= 3 ? sum / agree : Double.NaN;
    }

    //true if there's a recent picture with any tags in it
    //reads the tag list itself, the limelight's own valid check can say no even with tags in the list
    private boolean hasTags(LLResult result) {
        return result != null && result.getStaleness() <= maxStaleness && !result.getFiducialResults().isEmpty();
    }

    //the reason there are no tags, for telemetry
    private String whyNoTags(LLResult result) {
        if (result == null || result.getStaleness() > maxStaleness) {
            return "NOT CONNECTED, nothing from the limelight";
        }
        if (result.getPipelineIndex() != 0) {
            //the switch at init gets missed if the limelight was still starting up, so it tries again every second
            if (pipelineTimer.seconds() > 1) {
                pipelineTimer.reset();
                new Thread(() -> limelight.pipelineSwitch(0)).start(); //in the background so it can't slow the robot down
            }
            return "WRONG PIPELINE " + result.getPipelineIndex() + ", switching to 0";
        }
        return "connected, but the camera sees no tags";
    }

    //degrees from where odometry points to where the tags are, NaN if there's no new picture to use
    //maxSpin is how fast the camera can turn before pictures are too blurry, degrees per second
    private double tagError(Pose pose, Twist robotVel, double maxSpin) {
        if (limelight == null) {
            limelightStatus = "not found in the config";
            return Double.NaN;
        }
        LLResult result = limelight.getLatestResult();
        if (!hasTags(result)) {
            seesTag = false;
            limelightStatus = whyNoTags(result) + ", using odometry";
            return Double.NaN;
        }
        if (inDeadzone(pose)) {
            limelightStatus = "off, under the goal";
            return Double.NaN;
        }
        if (Math.abs(getRate() + Math.toDegrees(robotVel.omega)) > maxSpin) { //how fast the camera really turns
            limelightStatus = "waiting, camera is moving fast";
            return Double.NaN;
        }
        double pictureTime = result.getTimestamp() != 0 ? result.getTimestamp() : result.getControlHubTimeStamp();
        if (pictureTime == lastTrimTime) {
            return Double.NaN;
        }
        lastTrimTime = pictureTime;

        //the picture is a little old, so use where the robot was when it was taken
        double age = (System.currentTimeMillis() - result.getControlHubTimeStamp() + result.getCaptureLatency()
                + result.getTargetingLatency() + result.getParseLatency()) / 1000;
        double cos = Math.cos(pose.heading());
        double sin = Math.sin(pose.heading());
        double x = pose.x() + offsetX() * cos - turretOffsetY * sin - (robotVel.vx * cos - robotVel.vy * sin) * age;
        double y = pose.y() + offsetX() * sin + turretOffsetY * cos - (robotVel.vx * sin + robotVel.vy * cos) * age;
        double heading = pose.heading() - robotVel.omega * age;

        int side = pose.x() > sideLineX ? 1 : -1;
        double tagAngle = angleFromTags(result, side, heading, true);
        if (!seesTag) {
            //only sees the red tags on the other side, so odometry has the wrong side
            tagAngle = angleFromTags(result, -side, heading, true);
        }
        if (!seesTag) {
            limelightStatus = "sees no red tags, using odometry";
            return Double.NaN;
        }
        double off = tagAngle - Math.toDegrees(Math.atan2(goalY - y, getGoalX(pose) - x) - heading);
        off -= 360 * Math.round(off / 360);
        if (tagCount == 1 && Math.abs(off) > 40) { //1 tag needs a good heading, so this can't be right
            limelightStatus = String.format("ignored, %.0f degrees off", off);
            return Double.NaN;
        }
        limelightStatus = String.format("not sure yet, sees %d tags, %.1f degrees off", tagCount, off);
        return off;
    }

    //forgets the limelight's fix, for when the robot's location gets reset
    public void resetTagTrim() {
        tagTrim = 0;
        lockedTrim = 0;
        recentCount = 0;
    }

    //what the limelight is doing, for telemetry
    public String getLimelightStatus() {
        return limelightStatus;
    }

    //degrees the limelight is adding to the odometry aim
    public double getTagTrim() {
        return tagTrim;
    }

    //pd toward targetAngle, turretRate is how fast the target is moving in degrees per second
    //stays on the last target without picking a new one, for when the tags drop out for a moment
    public void holdTarget() {
        moveToTarget(getAngle(), 0);
    }

    //points the turret at a set angle from robot forward, 0 is straight
    public void aimAtAngle(double angle) {
        targetAngle = angle;
        moveToTarget(getAngle(), 0);
    }

    private void moveToTarget(double currentAngle, double turretRate) {
        double error = targetAngle - currentAngle;

        double power = 0;
        boolean tracking = smoothAim && Math.abs(turretRate) > 10; //the robot is moving, so it has to keep turning
        double close = 2; //degrees, close enough to stop
        if (smoothAim) {
            //stops within 0.6 degrees, then waits until it's 1.2 off to move again, so it doesn't twitch
            close = onTarget ? 1.2 : 0.6;
            onTarget = !tracking && Math.abs(error) <= close;
        }
        //slightly off but not moving, adds power until it does, 20 percent more each second and at most 10
        double dt = Math.min(0.05, moveTimer.seconds());
        moveTimer.reset();
        boolean stuck = smoothAim && !onTarget && !tracking && Math.abs(getRate()) < 5;
        stuckPower = stuck ? Math.min(0.1, stuckPower + 0.2 * dt) : 0;
        if (smoothAim && !onTarget) {
            //1.8 is kP, 1 is kD and slows it down before it gets there
            power += 1.8 / 100 * error + 1.0 / 1000 * (turretRate - getRate());
            if (tracking) {
                power += 0.9 / 1000 * turretRate; //kV, turns along with the robot instead of falling behind
            }
            //3 is kS to overcome friction, fades out near the target so it doesn't jerk
            power += 3.0 / 100 * Math.max(-1, Math.min(1, error + (tracking ? turretRate / 20 : 0)));
            power += stuckPower * Math.signum(error);
        } else if (Math.abs(error) > close) {
            power += 2.0 / 100 * error + 3.0 / 100 * Math.signum(error); //2 is kP, 3 is kS to overcome friction
        } else {
            //close enough, push back against any drift instead of just cutting power
            double rate = getRate();
            if (Math.abs(rate) > brakeDeadband) {
                double brakeCap = brakeMaxPower / 100;
                power += Math.max(-brakeCap, Math.min(brakeCap, -brakeGain / 100 * rate));
            }
        }

        //full power when it's more than 60 degrees off, like the wraparound, 60 percent for normal aiming
        double cap = smoothAim && Math.abs(error) > 60 ? 1 : 0.6;
        turret.setPower(Math.max(-cap, Math.min(cap, power)));
    }

    //finds the version of the angle (+/- 360) inside the turret limits that's closest to where it is now
    private double pickReachableAngle(double angle, double currentAngle) {
        //it can go a little past 180 so it doesn't flip back and forth, once the goal is past the buffer it spins around
        double best = closestInRange(angle, currentAngle, minAngle - wrapBuffer, maxAngle + wrapBuffer);
        if (!Double.isNaN(best)) {
            return best;
        }
        //no version fits, so go to whichever limit is closer to the goal
        double wrapped = angle - 360 * Math.floor((angle - (minAngle + maxAngle) / 2 + 180) / 360);
        return Math.max(minAngle, Math.min(maxAngle, wrapped));
    }

    private double closestInRange(double angle, double currentAngle, double low, double high) {
        double best = Double.NaN;
        for (int k = -2; k <= 2; k++) {
            double candidate = angle + 360 * k;
            if (candidate >= low && candidate <= high
                    && (Double.isNaN(best) || Math.abs(candidate - currentAngle) < Math.abs(best - currentAngle))) {
                best = candidate;
            }
        }
        return best;
    }
}