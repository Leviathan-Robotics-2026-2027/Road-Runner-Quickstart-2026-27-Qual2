package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

//same as TeleRedRight with two gamepads, but always starts in the same corner as TeleTest
@TeleOp(name = "TeleTest-DualController")
public class TeleTestDualController extends TeleRedRight {
    public TeleTestDualController() {
        useAutonEnd = false;
        useScaling = TeleTest.useScaling; //same switch as TeleTest
        corner = new Pose(-63, -63, 0); //red left corner, robot faces 0
    }
}
