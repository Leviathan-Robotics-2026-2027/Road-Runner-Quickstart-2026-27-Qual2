package org.firstinspires.ftc.teamcode.ProgrammingBoards;

import android.graphics.Color;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.util.ElapsedTime;

//motor "transfer" with color sensor "cs2", stops when it sees yellow
@Config
public class Transfer {
    //edit these live in the dashboard config tab
    public static double transferSpeed = 0.7; //full transfer speed, 0 to 1
    public static double shootSpeed = 0.9; //transfer speed when shooting, no color sensor, 0 to 1
    public static boolean useColorSensor = true; //false turns off the cs2 stop
    public static double yellowStopTime = 0.25; //seconds yellow has to be seen to count as 2 balls
    public static double stopDelay = 0.25; //keeps running this long after 2 balls are found, then stops

    //struggle stop, stops when the speed jumps around or drops a lot
    public static boolean useStallStop = false; //off for now, true turns on the struggle stop
    public static double spinUpTime = 0.3; //seconds to ignore after it starts spinning
    public static double fluctuationLimit = 0.7; //stops if speed jumps around more than this much of normal speed
    public static double fluctuationSmoothing = 0.3; //how fast the jumpiness reading follows the motor, 0 to 1
    public static double stallDrop = 0.5; //also stops if speed falls below this much of normal speed
    public static double stallTime = 0.1; //seconds it has to struggle before it stops
    public static double stallStopDelay = 0.1; //keeps running this long after a struggle is found, then stops
    public static double normalSmoothing = 0.1; //how fast normal speed follows the motor, 0 to 1
    public static double readEveryMs = 50; //only reads the sensor this often
    public static double gain = 10; //makes the sensor brighter, raise if colors read too dark

    //any hue below this counts as yellow
    public static double yellowBelow = 110;

    public DcMotorEx transfer;
    private final NormalizedColorSensor sensor;
    private final float[] hsv = new float[3];
    private final ElapsedTime readTimer = new ElapsedTime();
    private final ElapsedTime yellowTimer = new ElapsedTime();
    private boolean seesYellow = false;
    private double lastGain = -1;

    private final ElapsedTime runTimer = new ElapsedTime();
    private final ElapsedTime slowTimer = new ElapsedTime();
    private final ElapsedTime stallTimer = new ElapsedTime();
    private boolean wasRunning = false;
    private boolean slow = false;
    private boolean stalled = false;
    private double normalSpeed = 0;
    private double fluctuation = 0;

    public Transfer(HardwareMap hardwareMap){
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        sensor = hardwareMap.get(NormalizedColorSensor.class, "cs2");
    }

    //runs the transfer, but won't feed once isStopped is true
    //negative power (outtake) always works
    public void runTransfer(double pwr){
        if (useColorSensor && pwr > 0 && isStopped()) {
            pwr = 0;
        }
        transfer.setPower(checkStall(pwr * transferSpeed));
    }

    //runs at this power with no color sensor stop, still stops if it struggles
    public void runTransferNoSensor(double power){
        transfer.setPower(checkStall(power));
    }

    //true when the struggle stop has stopped the transfer
    public boolean isStalled(){
        return stalled;
    }

    //how much the speed is jumping around, compare to fluctuationLimit
    public double getFluctuation(){
        return fluctuation;
    }

    //gives back 0 once the motor struggles, stays stopped until it is let go
    private double checkStall(double power){
        //not feeding, resets the stall stop
        if (power <= 0) {
            wasRunning = false;
            stalled = false;
            slow = false;
            return power;
        }
        if (!wasRunning) {
            wasRunning = true;
            runTimer.reset();
        }
        if (stalled) {
            //waits stallStopDelay before actually stopping
            return stallTimer.seconds() >= stallStopDelay ? 0 : power;
        }
        if (!useStallStop) {
            return power;
        }
        double speed = Math.abs(transfer.getVelocity());
        //still spinning up, normal speed just follows the motor
        if (runTimer.seconds() < spinUpTime) {
            normalSpeed = speed;
            fluctuation = 0;
            return power;
        }
        //how far the speed is from normal, smoothed
        double off = normalSpeed > 0 ? Math.abs(speed - normalSpeed) / normalSpeed : 0;
        fluctuation += fluctuationSmoothing * (off - fluctuation);
        if (fluctuation > fluctuationLimit || speed < normalSpeed * stallDrop) {
            //timer starts when it first struggles
            if (!slow) {
                slow = true;
                slowTimer.reset();
            } else if (slowTimer.seconds() >= stallTime) {
                stalled = true;
                stallTimer.reset();
                return stallStopDelay > 0 ? power : 0;
            }
        } else {
            slow = false;
            normalSpeed += normalSmoothing * (speed - normalSpeed);
        }
        return power;
    }

    //true when yellow has been seen for yellowStopTime plus stopDelay
    public boolean isStopped(){
        updateSensor();
        return seesYellow && yellowTimer.seconds() >= yellowStopTime + stopDelay;
    }

    public boolean seesYellow(){
        updateSensor();
        return seesYellow;
    }

    private void updateSensor(){
        //too soon, keeps the last reading
        if (readTimer.milliseconds() < readEveryMs) {
            return;
        }
        readTimer.reset();
        //only sends gain when it changes
        if (gain != lastGain) {
            sensor.setGain((float) gain);
            lastGain = gain;
        }
        NormalizedRGBA rgba = sensor.getNormalizedColors();
        Color.colorToHSV(rgba.toColor(), hsv);
        boolean yellow = hsv[0] < yellowBelow;
        //timer starts when yellow first shows up
        if (yellow && !seesYellow) {
            yellowTimer.reset();
        }
        seesYellow = yellow;
    }

    //hue, saturation and brightness from the last reading, for tuning
    public double getHue() {
        return hsv[0];
    }

    public double getSaturation() {
        return hsv[1];
    }

    public double getBrightness() {
        return hsv[2];
    }
}
