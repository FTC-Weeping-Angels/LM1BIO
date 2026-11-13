package org.firstinspires.ftc.teamcode.Util;

import com.seattlesolvers.solverslib.geometry.Pose2d;

public class CustomMaths {
    // cw
    public Pose2d fieldToPedro(Pose2d p) {
        return new Pose2d(p.getY() + 72, 72 - p.getX(), p.getHeading() - Math.PI / 2);
    }
    // ccw
    public Pose2d pedroToField(Pose2d p) {
        return new Pose2d(72 - p.getY(), p.getX() - 72, p.getHeading() + Math.PI / 2);
    }

    public Pose2d polarToPose2d(double r, double theta) {
        return new Pose2d(r * Math.cos(theta), r * Math.sin(theta), 0);
    }

    public Pose2d pose2dToPolar(Pose2d pose) {
        return new Pose2d(Math.hypot(pose.getX(), pose.getY()), Math.atan2(pose.getY(), pose.getX()), pose.getHeading());
    }
}
