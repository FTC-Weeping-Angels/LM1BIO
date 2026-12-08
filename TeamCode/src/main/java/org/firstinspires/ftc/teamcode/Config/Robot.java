package org.firstinspires.ftc.teamcode.Config;
import android.util.Pair;

import com.pedropathing.follower.Follower;

import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Config.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Config.Subsystems.shootersauce;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Util.Alliance;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class Robot {

    public final Follower f;
    //
    private final LynxModule hub;
    public final shootersauce s;
    public final Intake i;
    public final Turret t;
    public Alliance a;
    final Timer loop = new Timer();
    public static Pose endPose;



    public Robot(HardwareMap h, Alliance a) {
        this.a = a;

        f = Constants.create(h);
        s = new shootersauce(h);
        i = new Intake(h);
        t = new Turret(h, false);

        hub = h.getAll(LynxModule.class).get(0);
        hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);

        loop.reset();
    }

    public void periodic() {
        periodic(true);
    }

    /** Runs the robot updates, optionally leaving shooter motor control to the caller. */
    public void periodic(boolean updateShooter) {
        if(loop.milliseconds() % 5 == 0) {
            hub.clearBulkCache();
        }
        f.update();
        i.periodic();
        i.updateBallDetectionLed();
        t.setPose(new Pair<>(f.pose().x(), f.pose().y()), Math.toDegrees(f.pose().heading()));
        t.update();
        s.periodic();
        if (updateShooter) {
            s.shooterspeed();
        }


    }

    public void stop() {endPose = f.pose(); }
}
