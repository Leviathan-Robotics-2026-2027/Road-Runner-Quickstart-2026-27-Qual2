package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.RevHubIMU;
import com.pedropathing.revhub.localizers.ThreeWheelIMUConfig;
import com.pedropathing.revhub.localizers.ThreeWheelIMULocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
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

    //dead wheels + imu, converted from the old road runner numbers, the tuner gives better ones
    //road runner's y offsets have the opposite sign of pedro's
    public static ThreeWheelIMUConfig localizerConfig = new ThreeWheelIMUConfig(c -> {
        c.leftEncoderName.set("leftBack"); //port each pod is plugged into
        c.rightEncoderName.set("rightFront");
        c.strafeEncoderName.set("leftFront");
        c.imuName.set("imu");
        //how the control hub is mounted
        c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP)));
        c.leftPodY.set(5.067); //inches, left is positive
        c.rightPodY.set(-4.562);
        c.strafePodX.set(-5.581); //inches, forward is positive
        c.forwardTicksToInches.set(0.0019765);
        c.strafeTicksToInches.set(0.0019765);
        c.turnTicksToRadians.set(0.0019765);
        c.leftEncoderDirection.set(Encoder.REVERSE);
        c.rightEncoderDirection.set(Encoder.REVERSE);
        c.strafeEncoderDirection.set(Encoder.FORWARD);
    });

    //path following, empty until the foresight tuner fills it in
    //autons crash at init until then
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
    });

    //just the location tracking, works without the foresight tuner
    public static Localizer createLocalizer(HardwareMap h) {
        //reads all the encoders at once, keeps the loop fast
        for (LynxModule hub : h.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        return new ThreeWheelIMULocalizer(h, localizerConfig);
    }

    public static Follower create(HardwareMap h) {
        return new Follower(
                createLocalizer(h),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
