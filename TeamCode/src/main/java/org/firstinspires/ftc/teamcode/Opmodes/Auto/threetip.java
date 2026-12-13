package org.firstinspires.ftc.teamcode.Opmodes.Auto;

import android.util.Pair;

import java.util.Arrays;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.Config.Commands.FollowPath;
import org.firstinspires.ftc.teamcode.Config.Paths.ThreetipPaths;
import org.firstinspires.ftc.teamcode.Config.Robot;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Localizer;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Control.LookUpTable;
import org.firstinspires.ftc.teamcode.Util.Alliance;
import org.firstinspires.ftc.teamcode.Util.OpModeCommand;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "threetip", group = "Autonomous")
@Config
public class threetip extends OpModeCommand {
    public static boolean debug = false;
    /**
     * When true the auto stays live after the last path instead of shutting down: the drivetrain
     * holds the park pose, the flywheel keeps spinning at the LUT RPM for the parked distance, and
     * the turret keeps tracking the hive until the Driver Station ends the match at 30 s. Defaults
     * to false, which parks and then idles the shooter.
     */
    public static boolean keepRunningAfterPaths = false;
    /**
     * Settle time between a path finishing and the shot that follows it, in milliseconds. Gives the
     * drivetrain time to finish braking out of the path and stops the camera/servos moving mid-read.
     * Used before every shot except the preload (Shoot 1); Dashboard-tunable.
     */
    public static double SETTLE_BEFORE_SHOT_MS = 400;
    private static final double HIVE_SELECTION_Y_IN = 70.75;
    private static final double STARTING_SHOOTER_HOOD_POSITION = 0.9;

    private Robot r;
    private Localizer localizer;
    private CommandScheduler scheduler;
    private ThreetipPaths paths;
    private final LookUpTable shooterTable = new LookUpTable();
    private boolean shooterControlEnabled, tipRecovery;
    /**
     * Alliance picked on the Driver Station during init (G1 triangle). It drives the tag set the
     * tip detection is allowed to count, so it has to be selectable without a rebuild.
     */
    private Alliance alliance = Alliance.RED;
    private boolean previousTriangle;
    private double shooterDistance;
    private double shooterTargetVelocity;
    private String currentPathName = "Preload to Shoot 1";

    @Override
    public void initialize() {
        r = new Robot(hardwareMap, alliance);
        r.s.stopShooter();
        // TIP DETECTION: the auto localizes with Pedro, but isTipped() still needs a Localizer to
        // read a Limelight frame. The camera stays idle until the approach to Back 2, where
        // pollLimelight() starts it early enough to have live frames for the one-shot check.
        localizer = new Localizer(hardwareMap);
        paths = new ThreetipPaths();
        r.f.setPose(paths.startPose);
        r.f.update();
        r.t.setPose(new Pair<>(r.f.pose().x(), r.f.pose().y()),
                Math.toDegrees(r.f.pose().heading()));
        r.t.setMode(Turret.Mode.odo);
        shooterControlEnabled = false;
        tipRecovery = false;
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

                // preload Spinup
                new WaitCommand(600),
                markPath("Shoot 1"),
                shoot(), // Shoot preload at the Shoot 1 pose.

                // to Garden
                markPath("shoot1ToGarden"),
                new ParallelCommandGroup(
                        r.i.intakeUntilTopBall(),
                        new FollowPath(r, paths.next())
                ),

                // to Shoot 3*
                markPath("gardenToCrossShoot3"),
                new FollowPath(r, paths.next()),
//                new ParallelDeadlineGroup(
//                        new SequentialCommandGroup(
//                                new WaitCommand(1000),
//                                r.i.flowerdown()
//                        )
//                ),

                // Shoot 3* techically, thats how I am labling it dont worry about it.
                new WaitCommand((long) SETTLE_BEFORE_SHOT_MS),
                markPath("Shoot 3"),
                shoot(),
                r.i.flowerdown(),

                //Shoot 4, the flower is already down
                markPath("shoot3ToFlowerShoot4"),
                new ParallelCommandGroup(
                        r.i.intakeUntilTopBall(),
                        new FollowPath(r, paths.next()
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.75)), 0.92)
                ),
                new WaitCommand((long) SETTLE_BEFORE_SHOT_MS),
                markPath("Shoot 4"),
                shoot(),

                // to Alliance
                markPath("flowerShoot4ToAlliance"),
                r.i.flowerup(),
                new ParallelCommandGroup(
                        r.i.intakeUntilTopBall(),
                        new FollowPath(r,paths.next()
                                .with(Constants.foresightConfig.maxPathSpeed.at(.6)), 0.92)
                ),

                // to Check double tip.
                markPath("allianceToBack2"),
                // TIP DETECTION: start scanning before the check. isTipped() reads the latest poll,
                // so the camera must already be running (and reporting pipeline 9) by the time the
                // ConditionalCommand below evaluates it; starting it there would read no frame.
                new InstantCommand(localizer::pollLimelight),
                new FollowPath(r, paths.next()),
                new WaitCommand((long) SETTLE_BEFORE_SHOT_MS),
                new ConditionalCommand(
                        new InstantCommand(),   // TIP DETECTION: tipped -> hold the shot
                        // TIP DETECTION: not tipped -> shoot. Shooting here means the robot is
                        // empty, so flag the recovery shot for the next shooting pose.
                        new SequentialCommandGroup(
                                new InstantCommand(() -> tipRecovery = true),
                                shoot()),
                        () -> !localizer.isTipped(r.allowedTagIds())), // TIP DETECTION
                // The tip check is one-shot; stop polling once it (and its shot, if taken) finishes.
                new InstantCommand(localizer::pauseLimelight),

                // to Shoot 5
                markPath("back2ToShoot5"),
                r.i.flowerdown(),
                new FollowPath(r, paths.next()),
                new WaitCommand((long) SETTLE_BEFORE_SHOT_MS),
                markPath("Shoot 5"),
                new ConditionalCommand(
                        new InstantCommand(),   // tipRecovery: already shot, nothing to fire
                        shoot(),                // no recovery: normal shot
                        () -> tipRecovery),


                // to Flower2
                markPath("shoot5ToFlower2"),
                new ParallelCommandGroup(
                        r.i.intakeUntilTopBall(),
                        new FollowPath(r, paths.next()
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.75)), .94)
                ),

                // to Shoot6
                markPath("flower2ToShoot6"),
                new FollowPath(r, paths.next()),
                r.i.nectardown(),
                new WaitCommand((long) SETTLE_BEFORE_SHOT_MS),
                markPath("Shoot 6"),
                shoot(),
                new ParallelCommandGroup(
                        new SequentialCommandGroup(
                                new WaitCommand(300),
                                r.i.flowerup()
                                ),
                        markPath("shoot6ToPark"),
                        new FollowPath(r, paths.next())
                ),
                r.i.idle(),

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

    private InstantCommand markPath(String pathName) {
        return new InstantCommand(() -> currentPathName = pathName);
    }

    private Command shoot() {
        return new SequentialCommandGroup(
                new InstantCommand(() -> shooterControlEnabled = true),
                r.i.transfer(),
                new WaitCommand(1000)
        );
    }

    @Override
    public void init_loop() {
        scheduler.run();
        // Alliance switch (edge-triggered so one press is one toggle). The Robot already exists by
        // now; only r.a is read at runtime (allowedTagIds), so updating it is enough.
        if (gamepad1.triangle && !previousTriangle) {
            alliance = (alliance == Alliance.RED) ? Alliance.BLUE : Alliance.RED;
            r.a = alliance;
        }
        previousTriangle = gamepad1.triangle;

        if (gamepad1.right_trigger >= 0.5) {
            r.i.set(1, 0.6, r.i.DOWN);
        } else if (gamepad1.left_trigger >= 0.5) {
            r.i.set(-1, -1, r.i.DOWN);
        } else {
            r.i.set(0, 0);
        }
        r.i.updateBallDetectionLed();

        telemetry.clearAll();
        telemetry.addData("Alliance (G1 triangle toggles)", alliance);
        telemetry.addData("G1 right trigger", "intake");
        telemetry.addData("G1 left trigger", "outtake");
        telemetry.addData("Tip detection tags (current pose)", Arrays.toString(r.allowedTagIds()));
        telemetry.update();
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
