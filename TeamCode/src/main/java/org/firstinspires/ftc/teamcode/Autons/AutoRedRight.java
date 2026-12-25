package org.firstinspires.ftc.teamcode.Autons;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Flywheel;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Gate;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Intake;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Ramp;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Transfer;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Turret;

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

    public static double turretOffX = 13; //turret holds still while x is between - and + this

    private MecanumDrive drive;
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
        Pose2d startPose = new Pose2d(63, -48, Math.toRadians(270)); //same as meep meep
        Pose2d corner = new Pose2d(63, -63, Math.toRadians(270));
        Pose2d middle = new Pose2d(0, -48, Math.toRadians(270));
        Pose2d farSpot = new Pose2d(-48, -24, Math.toRadians(180));
        Pose2d firstFlowerSpot = new Pose2d(-56, -24, Math.toRadians(180));
        Pose2d middleBack = new Pose2d(0, -42, Math.toRadians(270));
        Pose2d secondFlowerSpot = new Pose2d(23, -56, Math.toRadians(270));
        Pose2d finalShootSpot = new Pose2d(54, -36, Math.toRadians(180));
        Pose2d parkSpot = new Pose2d(-24, -62, Math.toRadians(180));

        intakeBoard = new Intake(hardwareMap);
        transferBoard = new Transfer(hardwareMap);
        gate = new Gate(hardwareMap); //starts closed
        ramp = new Ramp(hardwareMap);
        flywheel = new Flywheel(hardwareMap);
        turret = new Turret(hardwareMap);
        turret.resetAngle(); //turret must face robot forward at init
        battery = hardwareMap.voltageSensor.iterator().next();
        drive = new MecanumDrive(hardwareMap, startPose);

        Action cornerPickup = drive.actionBuilder(startPose)
                .strafeToLinearHeading(corner.position, corner.heading)
                .build();

        //crosses to the other side in one move
        Action firstCross = drive.actionBuilder(corner)
                .setTangent(Math.toRadians(90)) //starts backwards
                .splineToLinearHeading(new Pose2d(45, -50, Math.toRadians(270)), Math.toRadians(175)) //shapes the curve, no stop here
                .splineToLinearHeading(middle, Math.toRadians(180))
                .splineToSplineHeading(farSpot, Math.toRadians(120)) //turns to 180 on the way
                .build();

        Action toFirstFlower = drive.actionBuilder(farSpot)
                .strafeToLinearHeading(firstFlowerSpot.position, firstFlowerSpot.heading)
                .build();

        Action backUp = drive.actionBuilder(firstFlowerSpot)
                .strafeToLinearHeading(farSpot.position, farSpot.heading)
                .build();

        //curves back across into the second flower in one move
        Action secondFlower = drive.actionBuilder(farSpot)
                .setTangent(Math.toRadians(-55)) //starts steep
                .splineToSplineHeading(middleBack, Math.toRadians(0)) //turns to 270 on the way
                //at x = 0, still moving
                .afterDisp(0, () -> {
                    ramp.drop();
                    intaking = true;
                })
                .splineToLinearHeading(secondFlowerSpot, Math.toRadians(-70))
                .build();

        Action finalShoot = drive.actionBuilder(secondFlowerSpot)
                .setTangent(Math.toRadians(90)) //backs out first
                .splineToLinearHeading(finalShootSpot, Math.toRadians(0)) //turns to 180 on the way
                .build();

        Action park = drive.actionBuilder(finalShootSpot)
                .strafeToLinearHeading(parkSpot.position, parkSpot.heading)
                .build();

        waitForStart();
        if (isStopRequested()) return;

        //flywheel and turret run the whole time from here, see updateBoards
        //shoots as soon as the flywheel is up to speed
        run(waitForFlywheel());
        run(shoot());

        //drives into the corner with the intake on
        run(intake());
        run(cornerPickup);

        //leaves right away, intake turns off a little into the cross
        run(new ParallelAction(
                firstCross,
                new SequentialAction(new SleepAction(intakeOffTime), stopIntake())));
        crossed = true;
        run(shoot());

        //intake stays on from the shot, then into the first flower
        run(intake());
        ramp.drop();
        run(toFirstFlower);
        run(shoot(firstFlowerTime)); //gate open and everything on, then all off

        run(backUp);
        ramp.raise();

        //everything is off until x = 0, then the ramp drops and the intake turns on
        run(secondFlower);
        run(new SleepAction(secondFlowerTime)); //intake still on

        //ramp goes up partway through the move, intake still on
        run(new ParallelAction(
                finalShoot,
                new SequentialAction(
                        new SleepAction(rampUpTime),
                        new InstantAction(() -> {
                            ramp.raise();
                        }))));
        run(shoot()); //everything is off after

        run(park);

        //parked, everything stops
        flywheel.update(0, battery.getVoltage());
        turret.spinTurret(0);
        intakeBoard.runIntake(0);
        transferBoard.runTransfer(0);
        gate.close();
    }

    //turns on the intake and transfer with the color sensors, same as left bumper in intake test
    //stays on during the next moves until stopIntake
    private Action intake() {
        return new InstantAction(() -> intaking = true);
    }

    private Action stopIntake() {
        return new InstantAction(() -> intaking = false);
    }

    //done once the flywheel stays up to speed for readyHoldTime, or firstShotMaxWait runs out
    private Action waitForFlywheel() {
        return new Action() {
            private ElapsedTime waitTimer = null;
            private final ElapsedTime readyTimer = new ElapsedTime();

            @Override
            public boolean run(TelemetryPacket packet) {
                if (waitTimer == null) {
                    waitTimer = new ElapsedTime();
                }
                //not at speed yet, starts the hold time over
                if (Math.abs(flywheel.getShotVelocity() - flywheel.returnVel()) > readyTolerance) {
                    readyTimer.reset();
                }
                return readyTimer.seconds() < readyHoldTime && waitTimer.seconds() < firstShotMaxWait;
            }
        };
    }

    //opens the gate, waits for it, then runs the intake and transfer for shootTime without the color sensors, same as right bumper in flywheel test
    //gate closes and everything stops after, unless intake() is called right after
    private Action shoot() {
        return shoot(shootTime);
    }

    //same but for a set number of seconds
    private Action shoot(double seconds) {
        return new SequentialAction(
                new InstantAction(() -> {
                    intaking = false;
                    shooting = true;
                }),
                new SleepAction(Gate.openTime + seconds), //gate wait doesn't cut into the shot
                new InstantAction(() -> {
                    shooting = false;
                }));
    }

    //runs one action until it's done, keeps everything else updated the whole time
    private void run(Action action) {
        while (opModeIsActive()) {
            TelemetryPacket packet = new TelemetryPacket();
            boolean running = action.run(packet);
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
            //done, the next action starts right away so the motors don't stop in between
            if (!running) {
                return;
            }
            updateBoards();
        }
    }

    private void updateBoards() {
        flywheel.setFacingBack(turret.isFacingBack()); //lower speed and p when facing back
        flywheel.update(flywheel.getShotVelocity(), battery.getVoltage());

        //tracks the hive on the robot's side, holds still near the middle
        Pose2d pose = drive.localizer.getPose();
        if (Math.abs(pose.position.x) <= turretOffX) {
            turret.brake();
        } else if (!(shooting && crossed && turret.aimAtTag(pose))) {
            //shots after the cross lock onto the april tags, this is for everything else or no tags seen
            turret.aimAtGoal(pose, new PoseVelocity2d(new Vector2d(0, 0), 0));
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
