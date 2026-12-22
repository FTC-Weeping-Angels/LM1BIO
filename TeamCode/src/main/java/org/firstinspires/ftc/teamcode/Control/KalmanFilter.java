package org.firstinspires.ftc.teamcode.Control;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Util.RobotConstants;


public class KalmanFilter {

    private double x;
    private double y;

    private double px;
    private double py;

    Pose lastPose;


    public KalmanFilter(Pose startPose, double q, double r) {

        lastPose = startPose;

        x = startPose.x();
        y = startPose.y();


        this.px = 1;
        this.py = 1;


        RobotConstants.KALMAN_Q = q;
        RobotConstants.KALMAN_R = r;

    }

    public void predict(Pose odomPose) {
        x += odomPose.x() - lastPose.x();
        y += odomPose.y() - lastPose.y();


        px += RobotConstants.KALMAN_Q;
        py += RobotConstants.KALMAN_Q;



        lastPose = odomPose;
    }


    public void correct(Pose llPose, double distance) {

        double scale = distance / 70;
        double rAdjusted = RobotConstants.KALMAN_R * (1 + scale * scale);

        rAdjusted = Math.min(rAdjusted, 10.0);


        // Kalman gain.
        double kx = px / (px + rAdjusted);
        double ky = py / (py + rAdjusted);


        double dx = llPose.x() - x;
        double dy = llPose.y() - y;
        if (Math.hypot(dx, dy) > 90) return;


        x += kx * (llPose.x() - x);
        y += ky * (llPose.y() - y);


        // Update uncertainty.
        px = (1 - kx) * px;
        py = (1 - ky) * py;

    }


    public Pose getFusionPose(double heading) {
        return new Pose(x, y, heading);
    }




    public double getX() { return x; }
    public double getY() { return y; }

}