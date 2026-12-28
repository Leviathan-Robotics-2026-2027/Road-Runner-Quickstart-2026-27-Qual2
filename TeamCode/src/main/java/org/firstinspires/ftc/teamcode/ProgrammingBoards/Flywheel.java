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
    //shotVelocity and kP are for closeDistance, 1540 and 100 are for 67.2 inches (robot at -62, -62), in between is a curve that starts flat
    public static double closeDistance = 40; //inches to the goal, robot at -56, -13

    public static boolean batteryScaling = true; //true scales the feedforward to the battery voltage

    private static final double gainScale = 10000;

    public DcMotorEx flywheel;
    private final ElapsedTime timer = new ElapsedTime();
    private double lastError = 0;
    private double lastPower = 0;
    private boolean facingBack = false;
    private double farAmount = 0; //0 is close, 1 is far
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

    //inches to the goal, call every loop to scale the speed and p, stays at close if this is never called
    public void setDistance(double inches){
        double amount = Math.max(0, Math.min(1, (inches - closeDistance) / (67.2 - closeDistance))); //67.2 is the far distance
        farAmount = (Math.exp(3 * amount) - 1) / (Math.exp(3) - 1); //starts flat, gets steep later, higher than 3 is flatter at the start
    }

    //shotVelocity, higher when far, lower when the turret faces back
    public double getShotVelocity(){
        double velocity = shotVelocity + farAmount * (1540 - shotVelocity); //1540 is the far velocity
        return facingBack ? velocity - 10 : velocity; //a little lower when facing back
    }

    //kP, higher when far, lower when the turret faces back
    public double getShotP(){
        double p = kP + farAmount * (100 - kP); //100 is the far p
        return facingBack ? p - 10 : p; //a little lower when facing back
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
