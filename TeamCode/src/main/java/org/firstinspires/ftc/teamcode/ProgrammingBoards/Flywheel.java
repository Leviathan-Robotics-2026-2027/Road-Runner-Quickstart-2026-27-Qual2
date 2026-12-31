package org.firstinspires.ftc.teamcode.ProgrammingBoards;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
public class Flywheel {
    //edit these live in the dashboard config tab
    //kP and the hardcoded kV and kD are divided by 10000 in the math so they stay whole-ish numbers
    public static double shotVelocity = 1430; //flywheel speed every auton and teleop uses, ticks per second
    public static double kP = 50; //push back against speed error
    //distance scaling, only on when setDistance is called
    //tested {inches from the robot center to the goal, speed}, closest first, straight lines in between, all lowered by 5 after testing
    //speeds are for shotVelocity 1430, changing shotVelocity moves all of them
    private static final double[][] testedSpeeds = {{31, 1405}, {39, 1415}, {47, 1425}, {50.3, 1445}, {52, 1450}};

    public static boolean batteryScaling = true; //true scales the feedforward to the battery voltage

    private static final double gainScale = 10000;

    public DcMotorEx flywheel;
    private final ElapsedTime timer = new ElapsedTime();
    private double lastError = 0;
    private double lastPower = 0;
    private boolean facingBack = false;
    private double pChange = 0; //added to kP right now
    private boolean sideways = false;
    private boolean levelWithGoal = false;
    private boolean scaling = false; //true once setDistance is called, autons never call it
    private double distance = 47; //inches from the robot center to the goal
    private double smoothVoltage = -1; //battery voltage with the quick dips smoothed out

    public Flywheel(HardwareMap hardwareMap){
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        //we do the pidf ourselves, the encoder is still read for velocity
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    //call every loop before getShotVelocity and update
    public void setFacingBack(boolean facingBack){
        this.facingBack = facingBack;
    }

    //adds this to kP until it's changed again, only for single shots in auton
    public void setPChange(double pChange){
        this.pChange = pChange;
    }

    //only used with the distance scaling, call every loop
    public void setSideways(boolean sideways){
        this.sideways = sideways;
    }

    //only used with the distance scaling, call every loop, true when the robot's y is close to the goal's y
    public void setLevelWithGoal(boolean levelWithGoal){
        this.levelWithGoal = levelWithGoal;
    }

    //inches from the robot center to the goal, call every loop to scale the speed, uses shotVelocity if this is never called
    public void setDistance(double inches){
        distance = inches;
        scaling = true;
    }

    //speed for this distance from the tested points
    private static double speedAt(double inches){
        double[] last = testedSpeeds[0];
        if (inches <= last[0]) {
            return last[1]; //closer than tested, stays at the closest speed
        }
        for (double[] point : testedSpeeds) {
            if (inches <= point[0]) {
                return last[1] + (inches - last[0]) / (point[0] - last[0]) * (point[1] - last[1]);
            }
            last = point;
        }
        return last[1]; //farther than the last point, stays at the max speed
    }

    //shotVelocity, higher when far, lower when the turret faces back
    public double getShotVelocity(){
        double velocity = scaling ? speedAt(distance) + shotVelocity - 1430 : shotVelocity;
        if (scaling && levelWithGoal) {
            velocity -= 7.5;
        }
        if (facingBack) {
            return velocity - (scaling ? 20 : 10); //autons were tuned with 10
        }
        return scaling && sideways ? velocity - 5 : velocity;
    }

    //kP, lower when the turret faces back
    public double getShotP(){
        double p = kP + pChange;
        if (facingBack) {
            return p - 10;
        }
        return scaling && sideways ? p - 5 : p;
    }

    //call every loop
    public void update(double targetVelocity, double batteryVoltage){
        double dt = timer.seconds();
        timer.reset();
        //skip the first loop and any long pauses so d doesn't spike
        if (dt <= 0 || dt > 0.1) {
            dt = 0;
        }

        if (targetVelocity <= 0) {
            lastError = 0;
            lastPower = 0;
            flywheel.setPower(0);
            return;
        }

        double error = targetVelocity - returnVel();

        double derivative = dt > 0 ? (error - lastError) / dt : 0;
        lastError = error;

        double feedforward = 4.6 / gainScale * targetVelocity + 0.01 / 100; //kV 4.6 is base power for a speed, kS 0.01 is percent power to overcome friction
        if (batteryScaling) {
            //intake and other motors make the reading jump, so follow it slowly
            if (smoothVoltage < 0) {
                smoothVoltage = batteryVoltage;
            } else {
                smoothVoltage += 0.05 * (batteryVoltage - smoothVoltage); //low number ignores quick dips from other motors
            }
            //same speed needs the same numbers on any charge
            feedforward *= 12 / smoothVoltage; //12 is the voltage kV and kS are tuned for
        }
        double feedback = (getShotP() * error + 0.2 * derivative) / gainScale; //0.2 is kD, damps fast changes

        //never drive backwards, just coast down if too fast
        lastPower = Math.max(0, Math.min(1, feedforward + feedback));
        flywheel.setPower(lastPower);
    }

    public double returnVel(){
        return flywheel.getVelocity();
    }

    public double returnPower(){
        return lastPower;
    }
}
