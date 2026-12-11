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
    public static double SETTLE_BEFORE_SHOT_MS = 500;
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
        // read a Limelight frame. Nothing is polled until isTipped() is called.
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
                // The preload shot keeps a fixed settle time; every shot after it uses
                // SETTLE_BEFORE_SHOT_MS.
                new WaitCommand(600),
                markPath("Shoot 1"),
                shoot(), // Shoot preload at the Shoot 1 pose.
                markPath("shoot1ToGarden"),
                new ParallelCommandGroup(
                        r.i.intakeUntilTopBall(),
                        new FollowPath(r, paths.next())
                ),
//                new WaitCommand(400),
                markPath("gardenToShoot2"),
                new FollowPath(r, paths.next()),
                new InstantCommand(() -> r.i.flowerdown()),
//                // TIP DETECTION example: shoot at Shoot 2 only while the HIVE has not tipped. isTipped() reads
//                // its own Limelight frame right here (the tag set comes from the current zone and
//                // alliance), so there is no cached frame to wait for and nothing extra to poll.
//                new ConditionalCommand(
//                        new InstantCommand(),   // tipped: hold the shot
//                        shoot(),                // not tipped: shoot
//                        () -> localizer.isTipped(r.allowedTagIds())),
                // Move from Shoot 2 toward the cross / Shoot 3 area.
                markPath("shoot2ToCrossShoot3"),
                new FollowPath(r, paths.next()),
                new WaitCommand((long) SETTLE_BEFORE_SHOT_MS),
                markPath("Shoot 3"),
                shoot(),
                markPath("shoot3ToFlower"),
                new ParallelCommandGroup(
                        r.i.intakeUntilTopBall(),
                        new FollowPath(r, paths.next()
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.75)), 0.92)
                ),
                new WaitCommand((long) SETTLE_BEFORE_SHOT_MS),
                markPath("Shoot 4"),
                shoot(),
                markPath("flowerToBackShoot4"),
                new FollowPath(r, paths.next()),
                r.i.flowerup(),
                new WaitCommand(200),
                markPath("back4ToAlliance"),
                new ParallelCommandGroup(
                        r.i.intake(),
                        new FollowPath(r, paths.next()
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.75)), 0.92)
                ),
                new WaitCommand(400),
                markPath("allianceToBack2"),
                new FollowPath(r, paths.next()),
                // Same settle wait as the other shooting poses: the tip read and the shot below both
                // happen right after the path completes.
                new WaitCommand((long) SETTLE_BEFORE_SHOT_MS),
                new ConditionalCommand(
                        new InstantCommand(),   // TIP DETECTION: tipped -> hold the shot
                        // TIP DETECTION: not tipped -> shoot. Shooting here means the robot is
                        // empty, so flag the recovery shot for the next shooting pose.
                        new SequentialCommandGroup(
                                new InstantCommand(() -> tipRecovery = true),
                                shoot()),
                        () -> localizer.isTipped(r.allowedTagIds())), // TIP DETECTION
                markPath("back2ToShoot5"),
                new FollowPath(r, paths.next()),
                new WaitCommand((long) SETTLE_BEFORE_SHOT_MS),
                markPath("Shoot 5"),
                // tipRecovery is true when the tip-detection shot at "Back 2" already fired with an
                // empty robot, so this pose has no balls to shoot and must be skipped.
                new ConditionalCommand(
                        new InstantCommand(),   // tipRecovery: already shot, nothing to fire
                        shoot(),                // no recovery: normal shot
                        () -> tipRecovery),
                markPath("shoot5ToAlign2"),
                r.i.flowerdown(),
                new FollowPath(r, paths.next()),
                markPath("align2ToFlower2"),
                new ParallelCommandGroup(
                        r.i.intakeUntilTopBall(),
                        new FollowPath(r, paths.next()
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.75)), 0.90)
                ),
                new WaitCommand(400),
                markPath("flower2ToShoot6"),
                new FollowPath(r, paths.next()),
                new WaitCommand((long) SETTLE_BEFORE_SHOT_MS),
                markPath("Shoot 6"),
                // The nectar/flower moves run alongside the shot. They use requirement-free
                // InstantCommands: a ParallelCommandGroup throws if two of its children require the
                // same subsystem, and shoot() already requires Intake via r.i.transfer().
                new ParallelCommandGroup(
                        shoot(),
                        new SequentialCommandGroup(
                                new InstantCommand(() -> r.i.setNectarPosition(0.33)),
                                new WaitCommand(300),
                                new InstantCommand(() -> r.i.setdroppos(0.7))
                        )
                ),

                new ParallelCommandGroup(
                        markPath("shoot6ToPark"),
                        new FollowPath(r, paths.next())
                ),
                r.i.idle(),
                // idle() opens the blocker (pass-through); close it again while the robot is parked so
                // nothing can feed the flywheel.
                r.i.blockerOn(),
                // After the park path the Drivetrain keeps holding the pose until the Driver Station
                // ends the OpMode at 30 s. The shooter hold is opt-in: with keepRunningAfterPaths =
                // false (the default) the flywheel is stopped here, while true keeps it spinning at
                // the LUT RPM for the parked distance and the turret tracking the hive.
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
                new WaitCommand(1200)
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
