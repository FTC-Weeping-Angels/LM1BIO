package org.firstinspires.ftc.teamcode.Config.Commands;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.Config.Robot;

public class FollowPath extends CommandBase {
    private final Follower follower;
    private final Path path;
    private boolean holdEnd = true;
    private double maxPower = 1;
    private double completionThreshold = 0.975;
    private double tConstraint = .95;

    public FollowPath(Robot r, Path pathChain) {
        this.follower = r.f;
        this.path = pathChain;
    }

    public FollowPath(Robot r, Path pathChain, double tConstraint) {
        this.follower = r.f;
        this.path = pathChain;
        setCompletionThreshold(tConstraint);

    }

//    public FollowPath(Robot r, PathChain pathChain, double maxPower) {
//        this.follower = r.f;
//        this.path = pathChain;
//        this.maxPower = maxPower;
//    }

    public FollowPath(Robot r, Path pathChain, boolean holdEnd) {
        this.follower = r.f;
        this.path = pathChain;
        this.holdEnd = holdEnd;
    }

    public FollowPath(Robot r, Path pathChain, boolean holdEnd, double maxPower) {
        this.follower = r.f;
        this.path = pathChain;
        this.holdEnd = holdEnd;
        this.maxPower = maxPower;
    }

    /**
     * Decides whether or not to make the robot maintain its position once the path ends.
     * When enabled, a path cut short by {@link #setCompletionThreshold(double)} finishes the
     * remaining fraction under the follower's HOLD controller, and an interrupted path brakes
     * in place.
     *
     * @param holdEnd If the robot should maintain its ending position
     * @return This command for compatibility in command groups
     */
    public FollowPath setHoldEnd(boolean holdEnd) {
        this.holdEnd = holdEnd;
        return this;
    }

    /**
     * Sets the follower's maximum power
     * @param power Between 0 and 1
     * @return This command for compatibility in command groups
     */
    public FollowPath setMaxPower(double power) {
        this.maxPower = power;
        return this;
    }

    /**
     * Sets the T-value at which the follower will consider the path complete
     * @param t Between 0 and 1
     * @return This command for compatibility in command groups
     */
    public FollowPath setCompletionThreshold(double t) {
        this.completionThreshold = t;
        return this;
    }



    @Override
    public void initialize() {
       // follower.(this.maxPower);
        follower.follow(path);


    }



    @Override
//    public boolean isFinished() {
//        return follower.atParametricEnd();
//    }

    public boolean isFinished() {

        return follower.parametricCompletion() >= tConstraint;


    }

    @Override
    public void end(boolean interrupted) {
        if (!holdEnd) {
            return;
        }
        if (interrupted) {
            // Cancelled before the path finished (opmode stop, deadline group): brake where we
            // are instead of letting Pedro coast on to the endpoint unattended.
            follower.hold(follower.pose());
        } else if (!follower.atParametricEnd()) {
            // isFinished() releases at a threshold below 1 (0.975 by default), so the final
            // fraction of the path was never driven. Close it under HOLD so the robot actually
            // reaches - and stays at - the endpoint instead of rolling into the next command.
            follower.hold(path.endPose(), true);
        }
        // Otherwise the path ran to completion and Pedro is already holding the endpoint.
    }
}
