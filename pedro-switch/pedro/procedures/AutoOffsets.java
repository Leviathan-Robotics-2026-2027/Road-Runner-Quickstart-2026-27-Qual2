package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.utils.Angle;

//from the pedro quickstart, only the part the three wheel + imu tuner needs
class AutoOffsets {
    static Vector2D turnOffset(Pose position) {
        double heading = Angle.normalizeSigned(position.heading());
        if (Double.isNaN(heading) || Math.abs(heading) < Math.PI / 2) {
            throw new IllegalStateException("Turn about 180 degrees, only turned " + Math.round(Math.toDegrees(heading)) + ".");
        }
        double c = Math.cos(heading);
        double s = Math.sin(heading);
        double k = (c - 1) * (c - 1) + s * s;
        return Vector2D.cartesian(((c - 1) * position.x() + s * position.y()) / k, (-s * position.x() + (c - 1) * position.y()) / k);
    }
}
