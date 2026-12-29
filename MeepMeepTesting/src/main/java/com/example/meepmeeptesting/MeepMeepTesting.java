package com.example.meepmeeptesting;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.core.colorscheme.scheme.ColorSchemeRedDark;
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

        //just the first cross, shoot, then the first flower
        myBot.runAction(myBot.getDrive().actionBuilder(new Pose2d(63, -63, Math.toRadians(270)))
                .setTangent(Math.toRadians(90)) //starts backwards out of the corner
                .splineToConstantHeading(new Vector2d(45, -50), Math.toRadians(175)) //shapes the curve, no stop here
                .splineToConstantHeading(new Vector2d(0, -37), Math.toRadians(172)) //starts going up here, second half is an s
                .splineToSplineHeading(new Pose2d(-60, -34, Math.toRadians(180)), Math.toRadians(190)) //turns to 180 on the way
                .waitSeconds(1) //shoots
                //deep u into the flower, faces 180 the whole time
                .setTangent(Math.toRadians(0)) //backs straight out
                .splineToConstantHeading(new Vector2d(-55, -34), Math.toRadians(0))
                .splineToConstantHeading(new Vector2d(-47, -26), Math.toRadians(90)) //turning point of the u, no stop here
                .splineToConstantHeading(new Vector2d(-53, -18), Math.toRadians(180))
                .splineToConstantHeading(new Vector2d(-60, -18), Math.toRadians(180)) //straight into the flower
                .waitSeconds(2) //shoots from the flower
                .build());

        //other robot parked in the corner, 18 x 18, the tiny move is just so meep meep draws it there
        RoadRunnerBotEntity parkedBot = new DefaultBotBuilder(meepMeep)
                .setDimensions(18, 18)
                .setColorScheme(new ColorSchemeRedDark())
                .build();
        parkedBot.runAction(parkedBot.getDrive().actionBuilder(new Pose2d(-63, -63, 0))
                .strafeTo(new Vector2d(-62.9, -63))
                .waitSeconds(60)
                .build());

        try {
            // Corrected: Uses the full path AND adds the .png extension
            String path = System.getProperty("user.home") + "/Downloads/biobuzz-field-meepmeep.png";

            meepMeep.setBackground(ImageIO.read(new File(path)))
                    .setDarkMode(true)
                    .setBackgroundAlpha(0.95f)
                    .addEntity(myBot)
                    .addEntity(parkedBot)
                    .start();
        } catch (IOException e) {
            System.out.println("Could not find the image file in your Downloads folder!");
            e.printStackTrace();
        }
    }
}