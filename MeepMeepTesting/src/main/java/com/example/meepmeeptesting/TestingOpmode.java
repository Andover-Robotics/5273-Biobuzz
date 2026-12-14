package com.example.meepmeeptesting;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

public class TestingOpmode {
    // Replace these with the exact numeric values from org.firstinspires.ftc.teamcode.subsystems.Aimer
    public static double BOT_WIDTH = 18.0;
    public static double BOT_LENGTH = 18.0;
    public static double BOT_CENTER_TO_SHOOTER_OFFSET_Y = 0.0;

    // Single coordinate offset: converts 0..144 corner coordinates to -72..+72 MeepMeep coordinates
    public static double OFFSET_X = -72.0;
    public static double OFFSET_Y = -72.0;

    // 90 deg faces goals, 0 deg faces red goal side, 180 deg faces blue goal side, +Y is toward goals
    public static double startX = 144.0 + (BOT_WIDTH / 2.0);
    public static double startY = 48.0 + (BOT_LENGTH / 2.0 + BOT_CENTER_TO_SHOOTER_OFFSET_Y);
    public static double startAngle = Math.toRadians(-90.0);

    public static double shootPosOneX = 144.0 - 16.7 + (BOT_WIDTH / 2.0);
    public static double shootPosOneY = 48.0 + (BOT_LENGTH / 2.0 + BOT_CENTER_TO_SHOOTER_OFFSET_Y);

    public static double shootPosTwoX = 16.7;
    public static double shootPosTwoY = 48.0;

    public static double shootPosThreeX = 4.0 + BOT_WIDTH / 2.0;
    public static double shootPosThreeY = 36.0;

    public static double shootPosFourX = 144.0 - BOT_WIDTH / 2.0;
    public static double shootPosFourY = 48.0;

    public static double shootPosFiveX = 144.0 - BOT_WIDTH / 2.0;
    public static double shootPosFiveY = 48.0;

    public static double cornerIntakeStartX = 144.0 - (BOT_WIDTH / 2.0);
    public static double cornerIntakeStartY = 14.0 + (BOT_LENGTH / 2.0);
    public static double cornerIntakeStartAngle = -90.0;

    public static double cornerIntakeEndX = 144.0 - (BOT_WIDTH / 2.0);
    public static double cornerIntakeEndY = BOT_LENGTH / 2.0;
    public static double cornerIntakeEndAngle = -90.0;

    public static double flowerOneX = 144.0 - 50.0;
    public static double flowerOneY = 4.0 + BOT_LENGTH / 2.0;

    public static double flowerTwoX = 4.0 + BOT_WIDTH / 2.0;
    public static double flowerTwoY = 50.0;

    public static double teammateIntakeStartX = 16.0;
    public static double teammateIntakeStartY = 20.0 + BOT_LENGTH;
    public static double teammateIntakeEndX = 16.0;
    public static double teammateIntakeEndY = BOT_LENGTH;

    public static double leavePosX = 103.0;
    public static double leavePosY = 72.0;

    private static Pose2d toMeepMeepPose(Pose2d pose) {
        return new Pose2d(
                pose.position.x + OFFSET_X,
                pose.position.y + OFFSET_Y,
                pose.heading.log()
        );
    }

    public static void main(String[] args) {
        Pose2d startPose = toMeepMeepPose(new Pose2d(startX, startY, startAngle));

        Pose2d shootPosOne = toMeepMeepPose(new Pose2d(shootPosOneX, shootPosOneY, Math.toRadians(0.0)));
        Pose2d shootPosTwo = toMeepMeepPose(new Pose2d(shootPosTwoX, shootPosTwoY, Math.toRadians(0.0)));
        Pose2d shootPosThree = toMeepMeepPose(new Pose2d(shootPosThreeX, shootPosThreeY, Math.toRadians(0.0)));
        Pose2d shootPosFour = toMeepMeepPose(new Pose2d(shootPosFourX, shootPosFourY, Math.toRadians(180.0)));
        Pose2d shootPosFive = toMeepMeepPose(new Pose2d(shootPosFiveX, shootPosFiveY, Math.toRadians(180.0)));

        Pose2d cornerIntakeStart = toMeepMeepPose(new Pose2d(cornerIntakeStartX, cornerIntakeStartY, Math.toRadians(cornerIntakeStartAngle)));
        Pose2d cornerIntakeEnd = toMeepMeepPose(new Pose2d(cornerIntakeEndX, cornerIntakeEndY, Math.toRadians(cornerIntakeEndAngle)));

        Pose2d flowerOnePos = toMeepMeepPose(new Pose2d(flowerOneX, flowerOneY, Math.toRadians(270.0)));
        Pose2d flowerTwoPos = toMeepMeepPose(new Pose2d(flowerTwoX, flowerTwoY, Math.toRadians(180.0)));

        Pose2d teammateIntakePosStart = toMeepMeepPose(new Pose2d(teammateIntakeStartX, teammateIntakeStartY, Math.toRadians(90.0)));
        Pose2d teammateIntakePosEnd = toMeepMeepPose(new Pose2d(teammateIntakeEndX, teammateIntakeEndY, Math.toRadians(90.0)));

        Pose2d leavePos = toMeepMeepPose(new Pose2d(leavePosX, leavePosY, Math.toRadians(180.0)));

        MeepMeep meepMeep = new MeepMeep(800);

        RoadRunnerBotEntity bot = new DefaultBotBuilder(meepMeep)
                .setDimensions(BOT_WIDTH, BOT_LENGTH)
                // Match these constraints to your MecanumDrive / DriveConstants tuning
                .setConstraints(60.0, 60.0, Math.toRadians(180.0), Math.toRadians(180.0), 15.0)
                .build();

        Action autoAction = bot.getDrive().actionBuilder(startPose)
                // Preload -> Shoot 1
                .strafeToSplineHeading(shootPosOne.position, shootPosOne.heading.log())
                // Corner intake
                .strafeToSplineHeading(cornerIntakeStart.position, cornerIntakeStart.heading.log())
                .strafeToSplineHeading(cornerIntakeEnd.position, cornerIntakeEnd.heading.log())
                // Shoot 2
                .strafeToSplineHeading(shootPosTwo.position, shootPosTwo.heading.log())
                // Leave & Flower 1
                .strafeToSplineHeading(leavePos.position, leavePos.heading.log())
                .strafeToSplineHeading(flowerOnePos.position, flowerOnePos.heading.log())
                // Shoot 3
                .strafeToSplineHeading(shootPosThree.position, shootPosThree.heading.log())
                // Flower 2
                .strafeToSplineHeading(flowerTwoPos.position, flowerTwoPos.heading.log())
                // Shoot 4
                .strafeToSplineHeading(shootPosFour.position, shootPosFour.heading.log())
                // Teammate intake
                .strafeToSplineHeading(teammateIntakePosStart.position, teammateIntakePosStart.heading.log())
                .strafeToSplineHeading(teammateIntakePosEnd.position, teammateIntakePosEnd.heading.log())
                // Shoot 5
                .strafeToSplineHeading(shootPosFive.position, shootPosFive.heading.log())
                .build();

        bot.runAction(autoAction);

        meepMeep
                .setBackground(MeepMeep.Background.FIELD_DECODE_JUICE_DARK)
                .setDarkMode(true)
                .addEntity(bot)
                .start();
    }
}