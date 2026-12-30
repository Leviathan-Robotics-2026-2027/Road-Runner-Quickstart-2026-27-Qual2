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

        //backup timeline for when the hive didn't tip, waits are about as long as the real shots and pickups
        myBot.runAction(myBot.getDrive().actionBuilder(new Pose2d(63, -48, Math.toRadians(270)))
                .waitSeconds(1.6) //flywheel speeds up, shoots the first 4
                .strafeTo(new Vector2d(63, -63)) //corner pickup
                .waitSeconds(1.2)
                .setTangent(Math.toRadians(105)) //first cross, one big curve
                .splineToSplineHeading(new Pose2d(10, -41, Math.toRadians(180)), Math.toRadians(180))
                .splineToConstantHeading(new Vector2d(-58, -34), Math.toRadians(180))
                .waitSeconds(0.5) //looks for a tag, sees none
                .setTangent(Math.toRadians(-30)) //back to the start, below the hive supports
                .splineToConstantHeading(new Vector2d(-26, -42), Math.toRadians(0))
                .splineToConstantHeading(new Vector2d(60, -42), Math.toRadians(0)) //straight across, faces 180 the whole time
                .waitSeconds(1.1) //shoots 4
                .setTangent(Math.toRadians(180)) //same way back, right into the first flower
                .splineToConstantHeading(new Vector2d(-26, -42), Math.toRadians(180))
                .splineToConstantHeading(new Vector2d(-53, -15), Math.toRadians(180))
                .splineToConstantHeading(new Vector2d(-60, -15), Math.toRadians(180))
                .waitSeconds(1.7) //shoots from the flower
                .setTangent(Math.toRadians(0)) //backwards l with a 65 degree corner, down to the preload pickup
                .splineToConstantHeading(new Vector2d(-54, -15), Math.toRadians(0))
                .splineToConstantHeading(new Vector2d(-48.9, -19.5), Math.toRadians(-65))
                .splineToConstantHeading(new Vector2d(-33.7, -52.1), Math.toRadians(-65))
                .splineToConstantHeading(new Vector2d(-40.6, -63), Math.toRadians(180))
                .splineToConstantHeading(new Vector2d(-63, -63), Math.toRadians(180))
                .waitSeconds(1.5) //picks up and shoots from here
                .setTangent(Math.toRadians(20)) //second flower
                .splineToSplineHeading(new Pose2d(0, -42, Math.toRadians(270)), Math.toRadians(0))
                .splineToConstantHeading(new Vector2d(16, -42), Math.toRadians(0))
                .splineToConstantHeading(new Vector2d(23, -49), Math.toRadians(-90))
                .splineToConstantHeading(new Vector2d(23, -54.5), Math.toRadians(-90))
                .waitSeconds(0.5)
                .setTangent(Math.toRadians(90)) //last shot from the right side
                .splineToConstantHeading(new Vector2d(23, -47), Math.toRadians(90))
                .splineToSplineHeading(new Pose2d(54, -36, Math.toRadians(180)), Math.toRadians(0))
                .waitSeconds(1.1) //shoots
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