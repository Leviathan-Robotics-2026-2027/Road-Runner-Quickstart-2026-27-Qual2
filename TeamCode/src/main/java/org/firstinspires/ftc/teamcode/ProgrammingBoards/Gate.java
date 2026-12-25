package org.firstinspires.ftc.teamcode.ProgrammingBoards;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

//servo that blocks the balls from the flywheel, open to shoot
@Config
public class Gate {
    public static double openPosition = 0.23;
    public static double closedPosition = 0;
    public static double openTime = 0.1; //seconds to wait after opening before feeding

    public Servo gate;
    private boolean open = false;
    private final ElapsedTime openTimer = new ElapsedTime();

    public Gate(HardwareMap hardwareMap){
        gate = hardwareMap.get(Servo.class, "gate");
        close(); //starts closed
    }

    //safe to call every loop, the timer only starts the first time
    public void open(){
        if (!open) {
            openTimer.reset();
        }
        open = true;
        gate.setPosition(openPosition);
    }

    public void close(){
        open = false;
        gate.setPosition(closedPosition);
    }

    //true once it has been open for openTime
    public boolean isReady(){
        return open && openTimer.seconds() >= openTime;
    }

    public boolean isOpen(){
        return open;
    }
}
