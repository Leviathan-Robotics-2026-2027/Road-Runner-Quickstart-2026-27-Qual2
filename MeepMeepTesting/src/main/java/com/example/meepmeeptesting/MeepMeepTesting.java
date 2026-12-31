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

        //first shots don't tip the hive, and the shots from the left don't tip it back either
        //waits are about as long as the real shots and pickups
        myBot.runAction(myBot.getDrive().actionBuilder(new Pose2d(63, -48, Math.toRadians(270)))
                .waitSeconds(1.6) //flywheel speeds up, shoots the first 4
                .strafeTo(new Vector2d(63, -63)) //corner pickup
                .waitSeconds(1.2)
                .setTangent(Math.toRadians(105)) //first cross
                .splineToSplineHeading(new Pose2d(10, -41, Math.toRadians(180)), Math.toRadians(180))
                .splineToConstantHeading(new Vector2d(-58, -34), Math.toRadians(180))
                .waitSeconds(0.5) //looks for a tag, sees none
                .setTangent(Math.toRadians(-30)) //back to the start
                .splineToConstantHeading(new Vector2d(-26, -42), Math.toRadians(0))
                .splineToConstantHeading(new Vector2d(60, -42), Math.toRadians(0))
                .waitSeconds(1.6) //shoots 4
                .setTangent(Math.toRadians(180)) //same way back, right into the first flower
                .splineToConstantHeading(new Vector2d(-26, -42), Math.toRadians(180))
                .splineToConstantHeading(new Vector2d(-53, -17), Math.toRadians(180))
                .splineToConstantHeading(new Vector2d(-60, -17), Math.toRadians(180))
                .waitSeconds(2) //shoots from the flower
                .setTangent(Math.toRadians(0)) //backwards l down to the preload pickup
                .splineToConstantHeading(new Vector2d(-54, -17), Math.toRadians(0))
                .splineToConstantHeading(new Vector2d(-47.9, -21.6), Math.toRadians(-65))
                .splineToConstantHeading(new Vector2d(-32.8, -54), Math.toRadians(-65)) //steep part
                .setTangent(Math.toRadians(180)) //sharp corner, separate move
                .splineToConstantHeading(new Vector2d(-63.7, -54), Math.toRadians(180)) //first push
                .strafeTo(new Vector2d(-54, -54))
                .strafeTo(new Vector2d(-63.7, -54)) //second push
                .waitSeconds(2.1) //shoots from here
                .setTangent(Math.toRadians(20)) //second flower
                .splineToSplineHeading(new Pose2d(0, -42, Math.toRadians(270)), Math.toRadians(0))
                .splineToConstantHeading(new Vector2d(16, -42), Math.toRadians(0))
                .splineToConstantHeading(new Vector2d(23, -49), Math.toRadians(-90))
                .splineToConstantHeading(new Vector2d(23, -54.5), Math.toRadians(-90))
                .waitSeconds(1) //picks up and looks for a tag, sees none
                .setTangent(Math.toRadians(90)) //one smooth spline back to the preload spot, ramp goes up after leaving
                .splineToConstantHeading(new Vector2d(23, -51), Math.toRadians(90))
                .splineToSplineHeading(new Pose2d(3.2, -42.3, Math.toRadians(241)), Math.toRadians(184))
                .splineToSplineHeading(new Pose2d(-62, -54, Math.toRadians(180)), Math.toRadians(180))
                .waitSeconds(1.6) //shoots the second flower balls, already parked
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