package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.ProgrammingBoards.Turret;

//same as TeleRedRight, but aims at the blue hive and starts where AutoBlueRight ended
@TeleOp(name = "TeleBlueRight")
public class TeleBlueRight extends TeleRedRight {
    public TeleBlueRight() {
        corner = new Pose(-63, 63, 0); //blue right corner, robot faces 0
    }

    @Override
    public void runOpMode() throws InterruptedException {
        //put back to red after so the red programs aren't affected
        double redGoalY = Turret.goalY;
        Turret.goalY = Math.abs(redGoalY);
        try {
            super.runOpMode();
        } finally {
            Turret.goalY = redGoalY;
        }
    }
}
