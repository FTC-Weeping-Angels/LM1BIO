package org.firstinspires.ftc.teamcode.Util;

import com.acmerobotics.dashboard.config.Config;

@Config
public class RobotConstants {

    // Shooter tuning test defaults (used by testing OpModes only).
    public static double TEST_SHOOTER_RPM = 0;
    public static double TEST_HOOD_POSITION = 0.9;

    // Field geometry: PEDRO coordinates (inches, origin bottom-left, +X right, +Y up).
    public static double FIELD_SIZE_IN = 144.0;
    public static double FIELD_MIDLINE_Y_IN = 70.75; // redGarden (Garden hive) below, blueGarden (HP hive) above

    // FTC-centered field frame origin verified on the robot.
    public static double LIMELIGHT_FIELD_ORIGIN_X_IN = 70.75;
    public static double LIMELIGHT_FIELD_ORIGIN_Y_IN = 70.75;

    // Turret field targets in Pedro coordinates (inches, origin bottom-left, +X right, +Y up),
    // compared directly against Pinpoint poses.
    public static double HP_HIVE_X = 60;
    public static double HP_HIVE_Y = 90;
    public static double GARDEN_HIVE_X = 58;
    public static double GARDEN_HIVE_Y = 60;

    public static double KALMAN_Q = 0.003;
    public static double KALMAN_R = 8;
}
