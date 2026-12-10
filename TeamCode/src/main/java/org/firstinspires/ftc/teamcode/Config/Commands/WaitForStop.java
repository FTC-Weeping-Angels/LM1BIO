package org.firstinspires.ftc.teamcode.Config.Commands;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.Config.Robot;

/**
 * Blocks until the follower reports the robot as effectively stationary.
 *
 * <p>{@link FollowPath} releases at a parametric completion threshold (97.5%-99%), so the
 * drivetrain can still carry residual velocity when the next command (usually a transfer)
 * starts. This command closes that gap: it finishes as soon as the measured speed is under
 * {@link #MAX_LINEAR_IN_PER_SEC} and the rotation rate is under
 * {@link #MAX_ANGULAR_RAD_PER_SEC}, or when {@link #TIMEOUT_MS} expires so a noisy or slipped
 * localizer reading can never hang the autonomous.
 *
 * <p>The defaults are dashboard-tunable at runtime; edits do not persist into the opmode.
 */
@Config
public class WaitForStop extends CommandBase {
    /** Speed at or below which the robot counts as stopped, in inches/second. */
    public static double MAX_LINEAR_IN_PER_SEC = 1.0;
    /** Rotation rate at or below which the robot counts as stopped, in radians/second. */
    public static double MAX_ANGULAR_RAD_PER_SEC = 0.10;
    /** Fallback bound so a bad velocity reading cannot stall the auto, in milliseconds. */
    public static long TIMEOUT_MS = 1000;

    private final Follower follower;
    private final ElapsedTime timer = new ElapsedTime();

    public WaitForStop(Robot r) {
        this.follower = r.f;
    }

    @Override
    public void initialize() {
        timer.reset();
    }

    @Override
    public boolean isFinished() {
        Velocity v = follower.velocity();
        boolean stopped = v.toVector2D().magnitude() <= MAX_LINEAR_IN_PER_SEC
                && Math.abs(v.omega) <= MAX_ANGULAR_RAD_PER_SEC;
        return stopped || timer.milliseconds() >= TIMEOUT_MS;
    }
}
