package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.ThreeWheelConfig;
import com.pedropathing.revhub.localizers.ThreeWheelLocalizer;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

//pedro settings, run the tuners at 192.168.43.1:10158 and paste what they give here
public class Constants {
    //drive motors, same names and directions as the old road runner code
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront");
        c.backLeftName.set("leftBack");
        c.frontRightName.set("rightFront");
        c.backRightName.set("rightBack");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(true);
    });

    //dead wheels, guesses from the old road runner numbers, three wheel tuner gives the real ones
    public static ThreeWheelConfig localizerConfig = new ThreeWheelConfig(c -> {
        c.leftEncoderName.set("rightFront"); //left pod is plugged into the rightFront port
        c.rightEncoderName.set("leftBack"); //right pod is plugged into the leftBack port
        c.strafeEncoderName.set("leftFront");
        c.leftPodY.set(4.562); //inches, left is positive
        c.rightPodY.set(-5.067);
        c.strafePodX.set(-5.581);
        c.forwardTicksToInches.set(0.0019765);
        c.strafeTicksToInches.set(0.0019765);
        c.turnTicksToRadians.set(0.0002053);
        c.leftEncoderDirection.set(-1.0);
        c.rightEncoderDirection.set(-1.0);
        c.strafeEncoderDirection.set(1.0);
    });

    //path following, empty until the foresight tuner fills it in
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
    });

    public static Follower create(HardwareMap h) {
        return new Follower(
                new ThreeWheelLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
