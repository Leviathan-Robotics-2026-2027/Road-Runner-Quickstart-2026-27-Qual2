package org.firstinspires.ftc.teamcode.ProgrammingBoards;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

//gobilda rgb indicator, it's set like a servo and the position picks the color
@Config
public class Light {
    public static double orange = 0.333;
    public static double green = 0.5;

    public Servo light;
    private boolean showingBlue = false;
    private final ElapsedTime blueTimer = new ElapsedTime(); //since it turned blue
    private boolean wasLocked = false;
    private final ElapsedTime flashTimer = new ElapsedTime(); //since it locked on

    public Light(HardwareMap hardwareMap){
        light = hardwareMap.get(Servo.class, "light");
    }

    //call every loop, shows the ball color, orange and green flash the whole time it's locked on, red never flashes
    public void showBalls(double color, boolean locked){
        if (locked && !wasLocked) {
            flashTimer.reset();
        }
        wasLocked = locked;
        boolean flash = locked && (color == orange || color == green);
        setColor(flash && flashTimer.seconds() % 0.3 < 0.15 ? 0 : color); //starts off so the change shows right away
    }

    //solid blue for 1 second over any other color, for the corner reset
    public void showBlue(){
        showingBlue = true;
        blueTimer.reset();
    }

    //call every loop during init, slowly flashes pink when the battery is under 10 volts, off when it's fine
    public void showBattery(double volts){
        setColor(volts < 10 && flashTimer.seconds() % 1 < 0.5 ? 0.722 : 0); //0.722 is violet, closest it has to pink
    }

    public void setColor(double color){
        if (blueTimer.seconds() >= 1) {
            showingBlue = false;
        }
        light.setPosition(showingBlue ? 0.611 : color); //0.611 is blue
    }
}
