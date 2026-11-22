package org.firstinspires.ftc.teamcode.Util;

import com.seattlesolvers.solverslib.geometry.Pose2d;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class CustomMaths {
    // cw
    public Pose2d fieldToPedro(Pose2d p) {
        return new Pose2d(p.getY() + 70.75, 70.75 - p.getX(), p.getHeading() - Math.PI / 2);
    }
    // ccw
    public Pose2d pedroToField(Pose2d p) {
        return new Pose2d(70.75 - p.getY(), p.getX() - 70.75, p.getHeading() + Math.PI / 2);
    }

    public Pose2d polarToPose2d(double r, double theta) {
        return new Pose2d(r * Math.cos(theta), r * Math.sin(theta), 0);
    }

    public Pose2d pose2dToPolar(Pose2d pose) {
        return new Pose2d(Math.hypot(pose.getX(), pose.getY()), Math.atan2(pose.getY(), pose.getX()), pose.getHeading());
    }
}
