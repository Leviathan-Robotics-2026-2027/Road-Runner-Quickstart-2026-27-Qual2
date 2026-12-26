package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Matrix;
import com.pedropathing.controllers.Controller;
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
    //drive motors, names and directions from the mecanum tuner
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

    //dead wheels + imu, from the three wheel + imu tuner
    public static ThreeWheelIMUConfig localizerConfig = new ThreeWheelIMUConfig(c -> {
        c.leftEncoderName.set("leftFront"); //port each pod is plugged into
        c.rightEncoderName.set("rightBack");
        c.strafeEncoderName.set("leftBack");
        c.imuName.set("imu");
        //how the control hub is mounted
        c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP)));
        c.leftPodY.set(4.327631895803095); //inches, left is positive
        c.rightPodY.set(-4.3281692307003246);
        c.strafePodX.set(-6.4662398427689585); //inches, forward is positive
        c.forwardTicksToInches.set(0.0019951481669356454);
        c.strafeTicksToInches.set(0.0019725); //from a 70 inch push, the tuner push was off
        c.turnTicksToRadians.set(0.001962047781662927);
        c.leftEncoderDirection.set(Encoder.FORWARD);
        c.rightEncoderDirection.set(Encoder.FORWARD);
        c.strafeEncoderDirection.set(Encoder.REVERSE);
    });

    //path following, from the foresight tuner
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        //primary is for more than 2.5 inches off, secondary is for closer
        Controller primaryTranslationalForward = Controller.proportional(0.3191544581657772);
        Controller secondaryTranslationalForward = Controller.proportional(0.11791904432807072);
        Controller primaryTranslationalLateral = Controller.proportional(0.5604774194969896);
        Controller secondaryTranslationalLateral = Controller.proportional(0.20708143027166745);

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.011731874112177267));
        c.brake.set(Controller.proportionalFeedforward(0.009972092995350677));

        c.headingFeedback.set(Controller.proportional(4.074746122323466));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.07325051496413947, 0.004435205536639946));

        c.linearBrakeCoefficients.set(Matrix.diag(0.10477345899180797, 0.07923035620870268));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0016470896119936472, 0.0016518616440268526));

        //inches per second
        c.maxAchievableForwardVelocity.set(80.97629594350828);
        c.maxAchievableStrafeVelocity.set(58.042698657489176);
        c.naturalForwardDeceleration.set(37.29171554172874);
        c.naturalStrafeDeceleration.set(70.82926692755504);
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
