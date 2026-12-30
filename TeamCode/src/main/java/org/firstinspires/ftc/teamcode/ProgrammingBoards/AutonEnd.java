package org.firstinspires.ftc.teamcode.ProgrammingBoards;

import com.pedropathing.math.Pose;

//where auton ended, so teleop starts from there instead of the corner
//lasts through sloth loads, gone when the robot turns off
public class AutonEnd {
    public static void save(Pose pose) {
        System.setProperty("autonEnd", pose.x() + "," + pose.y() + "," + pose.heading());
    }

    //null means no auton ran since the robot turned on, or teleop already used it
    public static Pose get() {
        String saved = System.getProperty("autonEnd");
        if (saved == null) {
            return null;
        }
        String[] parts = saved.split(",");
        return new Pose(Double.parseDouble(parts[0]), Double.parseDouble(parts[1]), Double.parseDouble(parts[2]));
    }

    public static void clear() {
        System.clearProperty("autonEnd");
    }
}
