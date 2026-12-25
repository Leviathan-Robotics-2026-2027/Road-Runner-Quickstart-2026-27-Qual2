package org.firstinspires.ftc.teamcode.ProgrammingBoards;

import android.graphics.Color;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.util.ElapsedTime;

//motor "intake" with color sensor "cs1", stops when it sees yellow
@Config
public class Intake {
    //edit these live in the dashboard config tab
    public static double intakeSpeed = 0.75; //full intake speed, 0 to 1
    public static boolean useColorSensor = false; //false turns off the cs1 stop
    public static double yellowStopTime = 0.5; //seconds yellow has to be seen before it stops

    public static double readEveryMs = 50; //only reads the sensor this often
    public static double gain = 10; //makes the sensor brighter, raise if colors read too dark

    //any hue below this counts as yellow
    public static double yellowBelow = 110;

    public DcMotorEx intake;
    private final NormalizedColorSensor sensor;
    private final float[] hsv = new float[3];
    private final ElapsedTime readTimer = new ElapsedTime();
    private final ElapsedTime yellowTimer = new ElapsedTime();
    private final ElapsedTime ballTimer = new ElapsedTime(); //since a ball showed up
    private final ElapsedTime lastBallTimer = new ElapsedTime(); //since yellow was last seen
    private static final double maxGap = 0.12; //seconds yellow can drop out and still count as the same ball
    private boolean sawBall = false;
    private boolean seesYellow = false;
    private double lastGain = -1;

    public Intake(HardwareMap hardwareMap){
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        sensor = hardwareMap.get(NormalizedColorSensor.class, "cs1");
    }

    //runs the intake, but won't pull in while yellow has been seen for yellowStopTime
    //negative power (outtake) always works
    public void runIntake(double pwr){
        if (useColorSensor && pwr > 0 && isStopped()) {
            pwr = 0;
        }
        intake.setPower(pwr * intakeSpeed);
    }

    //runs at this power with no color sensor stop
    public void runIntakeNoSensor(double power){
        intake.setPower(power);
    }

    //true when yellow has been seen for yellowStopTime
    public boolean isStopped(){
        updateSensor();
        return seesYellow && yellowTimer.seconds() >= yellowStopTime;
    }

    //true when a ball has been seen for this many seconds, quick dropouts are ignored, doesn't stop anything
    public boolean seesYellowFor(double seconds){
        updateSensor();
        return sawBall && lastBallTimer.seconds() <= maxGap && ballTimer.seconds() >= seconds;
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
        if (yellow) {
            //new ball, not just a quick dropout
            if (!sawBall || lastBallTimer.seconds() > maxGap) {
                ballTimer.reset();
            }
            sawBall = true;
            lastBallTimer.reset();
        }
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
