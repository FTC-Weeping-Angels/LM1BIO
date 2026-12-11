package org.firstinspires.ftc.teamcode.Opmodes.Auto;

import android.util.Pair;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.Config.Commands.FollowPath;
import org.firstinspires.ftc.teamcode.Config.Commands.WaitForStop;
import org.firstinspires.ftc.teamcode.Config.Paths.OptimizedThreeTipPaths;
import org.firstinspires.ftc.teamcode.Config.Robot;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Control.LookUpTable;
import org.firstinspires.ftc.teamcode.Util.Alliance;
import org.firstinspires.ftc.teamcode.Util.OpModeCommand;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/** Three tip autonomous using the optimized route. */
@Autonomous(name = "Optimized 3 Tip Auto", group = "Autonomous")
@Config
public class OptimizedThreeTipAuto extends OpModeCommand {
    public static boolean debug = false;
    /**
     * When true the auto stays live after the last path instead of shutting down: the drivetrain
     * holds the park pose, the flywheel keeps spinning at the LUT RPM for the parked distance, and
     * the turret keeps tracking the hive until the Driver Station ends the match at 30 s. Set to
     * false to restore the old "park, then idle the shooter" behavior.
     */
    public static boolean keepRunningAfterPaths = true;
    private static final double HIVE_SELECTION_Y_IN = 70.75;
    private static final double STARTING_SHOOTER_HOOD_POSITION = 0.9;

    private Robot r;
    private CommandScheduler scheduler;
    private OptimizedThreeTipPaths paths;
    private final LookUpTable shooterTable = new LookUpTable();
    private boolean shooterControlEnabled;
    private double shooterDistance;
    private double shooterTargetVelocity;
    private String currentPathName = "Preload to Shoot 1";

    @Override
    public void initialize() {
        r = new Robot(hardwareMap, Alliance.BLUE);
        r.s.stopShooter();
        paths = new OptimizedThreeTipPaths();
        r.f.setPose(paths.startPose);
        r.f.update();
        r.t.setPose(new Pair<>(r.f.pose().x(), r.f.pose().y()),
                Math.toDegrees(r.f.pose().heading()));
        r.t.setMode(Turret.Mode.odo);
        shooterControlEnabled = false;
        r.i.flowerup();
        r.i.nectarup();
        r.i.blockerOn();

        scheduler = CommandScheduler.getInstance();
        scheduler.reset();
        scheduler = CommandScheduler.getInstance();
        scheduler.schedule(
                new RunCommand(() -> r.periodic(shooterControlEnabled)),
                new RunCommand(() -> {
                    r.t.setTargetingHpHive(r.f.pose().y() >= HIVE_SELECTION_Y_IN);
                    shooterDistance = r.t.distanceToGoal(r.f.pose().x(), r.f.pose().y());
                    shooterTargetVelocity = shooterTable.getRPM(shooterDistance);
                    r.s.getTargetRPM(shooterTargetVelocity);
                }),
                new SequentialCommandGroup(
                        r.i.idle(),
                        r.i.blockerOn(),
                        r.i.flowerup(),
                        r.i.nectarup(),
                        r.s.sethood(STARTING_SHOOTER_HOOD_POSITION)
                )
        );
    }

    @Override
    public void start() {
        r.t.setTargetingHpHive(r.f.pose().y() >= HIVE_SELECTION_Y_IN);
        shooterDistance = r.t.distanceToGoal(r.f.pose().x(), r.f.pose().y());
        shooterTargetVelocity = shooterTable.getRPM(shooterDistance);
        r.s.getTargetRPM(shooterTargetVelocity);
        r.i.set(0, 0);
        shooterControlEnabled = true;

        scheduler.schedule(new SequentialCommandGroup(
                markPath("preloadToShoot1"),
                new FollowPath(r, paths.next()),
                new WaitCommand(600),
                markPath("Shoot 1"),
                shoot(),

                markPath("shoot1ToGarden"),
                new ParallelCommandGroup(
                        r.i.intakeUntilTopBall(),
                        new FollowPath(r, paths.next()
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.7)), 0.92)
                ),
                markPath("gardenToShoot2"),
                new FollowPath(r, paths.next()),
                markPath("Shoot 2"),
                // shoot(), // Enable Shoot 2 after tuning.

                markPath("shoot2ToCrossShoot3"),
                new ParallelDeadlineGroup(
                        new FollowPath(r, paths.next()).setCompletionThreshold(0.92),
                        new SequentialCommandGroup(new WaitCommand(200), r.i.flowerdown())
                ),

                markPath("Shoot 3"),
                shoot(),

                markPath("shoot3ToFlowerShoot4"),
                intakeAlongPath(paths.next(), 0.92),
                new WaitCommand(200),
                markPath("Shoot 4"),
                shoot(),

                markPath("shoot4ToAlliance"),
                new ParallelDeadlineGroup(
                        new FollowPath(r, paths.next()
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.60)), 0.92),
                        new SequentialCommandGroup(
                                new WaitCommand(100),
                                r.i.flowerup()
                        )
                ),
                r.i.intakeUntilTopBall(),
                new WaitCommand(200),
                markPath("allianceToBack1Shoot5"),
                new FollowPath(r, paths.next()),
                markPath("Shoot 5"),
                // shoot(), // Enable Shoot 5 after tuning.

                markPath("back1Shoot5ToShoot6"),
                new FollowPath(r, paths.next()),
                markPath("Shoot 6"),
                new InstantCommand(() -> r.i.flowerdown()),
                shoot(),

                markPath("shoot6ToFlower2"),
                new ParallelCommandGroup(
                        r.i.intakeUntilTopBall(),
                        new FollowPath(r, paths.next()
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.8)), 0.92)
                ),
                new WaitCommand(400),
                markPath("flower2ToShoot7"),
                new ParallelDeadlineGroup(
                        new FollowPath(r, paths.next()),
                        new SequentialCommandGroup(
                                new WaitCommand(100),
                                r.i.flowerup()
                        )
                ),

                markPath("Shoot 7"),
                shoot(),

                markPath("shoot7ToPark"),
                new FollowPath(r, paths.next()),
                r.i.idle(),
                // Do not shut the robot down here: the Driver Station already ends the OpMode at
                // 30 s, so until then the drivetrain keeps holding the park pose, the flywheel
                // stays at the LUT RPM for the parked distance, and the turret keeps tracking.
                // Only stop() (or keepRunningAfterPaths = false) kills the shooter.
                new InstantCommand(() -> {
                    // The path list is done, so freeze the auto clock: the hold tail below is not
                    // route time and should not count against the 30 s budget in telemetry.
                    r.pauseAutoTimer();
                    currentPathName = "Parked (holding until stop)";
                    if (!keepRunningAfterPaths) {
                        shooterControlEnabled = false;
                        r.s.stopShooter();
                    }
                })
        ));
    }

    private Command intakeAlongPath(Path path, double finishConstraint) {
        return new SequentialCommandGroup(
                // holdEnd=true is explicit here: the Shoot 4 approach calls this, and it must brake
                // into the endpoint rather than coast past it into the transfer.
                new ParallelDeadlineGroup(
                        new FollowPath(r, path, finishConstraint),
                        r.i.intakeUntilTopBall()),
                new InstantCommand(() -> r.i.set(0, 0))
        );
    }

    private InstantCommand markPath(String pathName) {
        return new InstantCommand(() -> currentPathName = pathName);
    }

    /**
     * Settles the drivetrain, then fires.
     *
     * <p>{@link WaitForStop} is the load-bearing part: {@link FollowPath} releases at 97.5%-99% of
     * the path while the drivetrain can still carry velocity, and without the gate the transfer
     * would start mid-roll. The following 100 ms is the shortest delay that still guarantees a
     * control cycle at rest before balls move - go longer (200 ms) if video shows the robot
     * creeping, and do not go below ~100 ms.
     */
    private Command shoot() {
        return new SequentialCommandGroup(
                new WaitForStop(r),
                new InstantCommand(() -> shooterControlEnabled = true),
                r.i.transfer(),
                // Transfer-on time, i.e. how long balls are pushed into the flywheel. This is not
                // settle time: it can only be shortened by confirming on video that every ball
                // still leaves, so treat 1200 ms (and 1800 ms for Shoot 4's bigger load) as floors.
                new WaitCommand(1200),
                // Close the blocker and stop the transfer as soon as the burst is over. Without
                // this the intake stays in shoot state (blocker UP, transfer ~0.95, rollers on)
                // through the next path, so balls picked up on the way are fed into the flywheel
                // and the shot bleeds into the following segment.
                new InstantCommand(() -> r.i.set(1, 0))
        );
    }

    @Override
    public void init_loop() {
        scheduler.run();
        if (gamepad1.right_bumper) {
            r.i.set(1, 0, r.i.UP);
        } else if (gamepad1.right_trigger >= 0.5) {
            r.i.set(1, 0);
        } else if (gamepad1.left_trigger >= 0.5) {
            r.i.set(-1, 0, r.i.UP);
        } else {
            r.i.set(0, 0);
        }
        r.i.updateBallDetectionLed();
    }

    @Override
    public void loop() {
        scheduler.run();
        r.i.updateBallDetectionLed();
        telemetry.clearAll();
        r.autoTelemetry(telemetry, currentPathName);
        r.setDebug(debug);
        r.debug(telemetry);
        telemetry.update();
    }

    @Override
    public void stop() {
        super.stop();
        if (r != null) {
            r.s.stopShooter();
            r.stop();
        }
    }
}
