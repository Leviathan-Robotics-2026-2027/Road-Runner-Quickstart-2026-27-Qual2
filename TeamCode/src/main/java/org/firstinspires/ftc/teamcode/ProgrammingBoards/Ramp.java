package org.firstinspires.ftc.teamcode.ProgrammingBoards;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

//axon servo that raises and drops the ramp
@Config
public class Ramp {
    //0 to 1, -1 means not set yet so the ramp won't move
    public static double upPosition = 0;
    public static double downPosition = 0.47;

    public Servo ramp;

    //doesn't move until raise or drop is called
    public Ramp(HardwareMap hardwareMap){
        ramp = hardwareMap.get(Servo.class, "ramp");
    }

    public void raise(){
        moveTo(upPosition);
    }

    public void drop(){
        moveTo(downPosition);
    }

    private void moveTo(double position){
        if (position >= 0) {
            ramp.setPosition(position);
        }
    }
}
