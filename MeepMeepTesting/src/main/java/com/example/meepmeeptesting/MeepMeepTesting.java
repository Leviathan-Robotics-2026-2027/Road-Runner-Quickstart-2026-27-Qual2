package com.example.meepmeeptesting;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;
import javax.imageio.ImageIO;
import java.io.File;
import java.io.IOException;

public class MeepMeepTesting {
    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(800);

        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                .setDimensions(390 / 25.4, 420 / 25.4) //width, length in inches (390mm x 420mm)
                // Set bot constraints: maxVel, maxAccel, maxAngVel, maxAngAccel, track width
                .setConstraints(75, 75, Math.toRadians(270), Math.toRadians(270), 15)
                .build();

        //just the cross to the other side, starts at the scan spot
        //.strafeToLinearHeading(new Vector2d(x, y), Math.toRadians(heading))
        //.splineToLinearHeading(new Pose2d(x, y, Math.toRadians(heading)), Math.toRadians(tangent))
        myBot.runAction(myBot.getDrive().actionBuilder(new Pose2d(63, -48, Math.toRadians(270)))
                .waitSeconds(1)
                .strafeToLinearHeading(new Vector2d(63, -63), Math.toRadians(270))
                .setTangent(Math.toRadians(90)) //spline starts backwards, still stops here first
                .splineToLinearHeading(new Pose2d(45, -50, Math.toRadians(270)), Math.toRadians(175)) //shapes the curve, no stop here
                .splineToLinearHeading(new Pose2d(0, -48, Math.toRadians(270)), Math.toRadians(180))
                .splineToSplineHeading(new Pose2d(-48, -24, Math.toRadians(180)), Math.toRadians(120)) //turns to 180 on the way
                .waitSeconds(1)
                .strafeToLinearHeading(new Vector2d(-56, -24), Math.toRadians(180))
                .waitSeconds(1)
                .strafeToLinearHeading(new Vector2d(-48, -24), Math.toRadians(180)) //backs up
                .setTangent(Math.toRadians(-55)) //starts steep, stops here first
                .splineToSplineHeading(new Pose2d(0, -42, Math.toRadians(270)), Math.toRadians(0)) //turns to 270 on the way
                .splineToLinearHeading(new Pose2d(23, -56, Math.toRadians(270)), Math.toRadians(-70)) //starts flat
                .waitSeconds(1)
                .setTangent(Math.toRadians(90)) //backs out first
                .splineToLinearHeading(new Pose2d(54, -36, Math.toRadians(180)), Math.toRadians(0)) //turns to 180 on the way
                .waitSeconds(1)
                .strafeToLinearHeading(new Vector2d(-24, -62), Math.toRadians(180))

                .build());

        try {
            // Corrected: Uses the full path AND adds the .png extension
            String path = System.getProperty("user.home") + "/Downloads/biobuzz-field-meepmeep.png";

            meepMeep.setBackground(ImageIO.read(new File(path)))
                    .setDarkMode(true)
                    .setBackgroundAlpha(0.95f)
                    .addEntity(myBot)
                    .start();
        } catch (IOException e) {
            System.out.println("Could not find the image file in your Downloads folder!");
            e.printStackTrace();
        }
    }
}