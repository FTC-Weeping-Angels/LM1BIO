package org.firstinspires.ftc.teamcode.Config;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Single source of truth for every device name and fixed hardware orientation/configuration.
 * Tuning values (gains, offsets, coordinates) live in the subsystem/Constants @Config classes.
 */
public final class HardwareConfig {
    private HardwareConfig() {
    }

    // Drivetrain: this is the Pedro convention, shared by Drivetrain and pedro/Constants.
    public static final String LF_NAME = "lf";
    public static final String RF_NAME = "rf";
    public static final String LB_NAME = "lb";
    public static final String RB_NAME = "rb";
    public static final DcMotorSimple.Direction LF_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction RF_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction LB_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction RB_DIRECTION = DcMotorSimple.Direction.FORWARD;

    public static final String SHOOTER_NAME = "shooter";
    public static final String FRONT_SHOOTER_NAME = "frontshooter";
    public static final String HOOD_NAME = "hood1";
    public static final DcMotorSimple.Direction SHOOTER_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction FRONT_SHOOTER_DIRECTION = DcMotorSimple.Direction.REVERSE;

    public static final String TURRET_SERVO_1_NAME = "servo1";
    public static final String TURRET_SERVO_2_NAME = "servo2";

    public static final String INTAKE_NAME = "intake";
    public static final String TRANSFER_NAME = "transfer";
    public static final String STOPPER_NAME = "stopper";
    public static final String FLOWER_NAME = "flower";
    public static final String NECTAR_NAME = "nectar";
    public static final String LED_TRANSFER_NAME = "ledtransfer";
    public static final String TOP_BALL_NAME = "topball";
    public static final String BOTTOM_BALL_NAME = "botball";
    public static final DcMotorSimple.Direction INTAKE_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction TRANSFER_DIRECTION = DcMotorSimple.Direction.REVERSE;

    // Pinpoint localizer (shared by pedro/Constants and Localizer).
    public static final String PINPOINT_NAME = "pinpoint";
    public static final GoBildaPinpointDriver.GoBildaOdometryPods PINPOINT_POD =
            GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
    public static final double PINPOINT_X_OFFSET_IN = 3.1982;
    public static final double PINPOINT_Y_OFFSET_IN = -6.7594;
    public static final GoBildaPinpointDriver.EncoderDirection PINPOINT_X_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.REVERSED;
    public static final GoBildaPinpointDriver.EncoderDirection PINPOINT_Y_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.REVERSED;

    public static final String LIMELIGHT_NAME = "limelight";
    public static final int APRILTAG_PIPELINE = 9;
}
