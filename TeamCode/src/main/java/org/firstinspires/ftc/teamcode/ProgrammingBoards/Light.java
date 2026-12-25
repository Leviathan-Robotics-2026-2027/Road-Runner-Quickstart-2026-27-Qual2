package org.firstinspires.ftc.teamcode.ProgrammingBoards;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

//gobilda rgb indicator, it's set like a servo and the position picks the color
@Config
public class Light {
    public static double red = 0.28; //lower turns off, higher looks orange
    public static double yellow = 0.388;
    public static double green = 0.5;

    public Servo light;

    public Light(HardwareMap hardwareMap){
        light = hardwareMap.get(Servo.class, "light");
    }

    public void setColor(double color){
        light.setPosition(color);
    }
}
