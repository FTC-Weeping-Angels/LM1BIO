package org.firstinspires.ftc.teamcode.Opmodes.Auto;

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
import org.firstinspires.ftc.teamcode.Config.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Localizer;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Util.Alliance;
import org.firstinspires.ftc.teamcode.Util.FieldTags;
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
    private static final double STARTING_SHOOTER_HOOD_POSITION = 0.9;

    private Robot r;
    private Localizer localizer;
    private CommandScheduler scheduler;
    private ThreetipPaths paths;
    private boolean shooterControlEnabled, tipRecovery;
    /**
     * Alliance picked on the Driver Station during init (G1 triangle). It drives the tag set the
     * tip detection is allowed to count, so it has to be selectable without a rebuild.
     */
    private Alliance alliance = Alliance.RED;
    private boolean previousTriangle;
    private String currentPathName = "Preload to Shoot 1";

    @Override
    public void initialize() {
        // The blue path is not mirrored, so a BLUE robot reads the opposite side of the field.
        FieldTags.setBlueFlip(true);
        r = new Robot(hardwareMap, alliance);
        r.s.stop();
        // Vision only; Pedro owns the Pinpoint.
        localizer = new Localizer(hardwareMap);
        paths = new ThreetipPaths();
        r.f.setPose(paths.startPose);
        r.f.update();
        r.t.setMode(Turret.Mode.odo);
        shooterControlEnabled = false;
        tipRecovery = false;
        r.i.flowerUp();
        r.i.nectarUp();
        r.i.blockerOn();

        scheduler = CommandScheduler.getInstance();
        scheduler.reset();
        scheduler = CommandScheduler.getInstance();

        scheduler.schedule(
                new RunCommand(() -> r.periodic(shooterControlEnabled)),
                new SequentialCommandGroup(
                        r.i.idleCommand(),
                        r.i.blockerOnCommand(),
                        r.i.flowerUpCommand(),
                        r.i.nectarUpCommand(),
                        r.s.setHoodPositionCommand(STARTING_SHOOTER_HOOD_POSITION)
                )
        );
    }

    @Override
    public void start() {
        r.i.set(0, 0);
        shooterControlEnabled = true;
        scheduler.schedule(new SequentialCommandGroup(
                markPath("preloadToShoot1"),
                new FollowPath(r, paths.next()),

                // Give the flywheel time to reach the preload target.
                new WaitCommand(600),
                markPath("Shoot 1"),
                shoot(),

                markPath("shoot1ToGarden"),
                new ParallelCommandGroup(
                        r.i.intakeUntilTopBall(),
                        new FollowPath(r, paths.next())
                ),

                markPath("gardenToCrossShoot3"),
                new FollowPath(r, paths.next()),

                new WaitCommand((long) SETTLE_BEFORE_SHOT_MS),
                markPath("Shoot 3"),
                shoot(),
                r.i.flowerDownCommand(),

                markPath("shoot3ToFlowerShoot4"),
                new ParallelCommandGroup(
                        r.i.intakeUntilTopBall(),
                        new FollowPath(r, paths.next()
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.75)), 0.92)
                ),
                new WaitCommand((long) SETTLE_BEFORE_SHOT_MS),
                markPath("Shoot 4"),
                shoot(),

                markPath("flowerShoot4ToAlliance"),
                r.i.flowerUpCommand(),
                new ParallelCommandGroup(
                        r.i.intakeUntilTopBall(),
                        new FollowPath(r,paths.next()
                                .with(Constants.foresightConfig.maxPathSpeed.at(.6)), 0.92)
                ),

                markPath("allianceToBack2"),
                // Start the camera during the approach so the one-shot tip check has a fresh frame.
                new InstantCommand(localizer::start),
                new FollowPath(r, paths.next()),
                new WaitCommand((long) SETTLE_BEFORE_SHOT_MS),
                new ConditionalCommand(
                        new InstantCommand(), // Tipped: hold the shot.
                        // Not tipped: shoot here and flag recovery because the robot is empty.
                        new SequentialCommandGroup(
                                new InstantCommand(() -> tipRecovery = true),
                                shoot()),
                        () -> !localizer.isTipped(r.allowedTagIds())),
                // The tip check is one-shot; stop polling once it finishes.
                new InstantCommand(localizer::pause),

                markPath("back2ToShoot5"),
                r.i.flowerDownCommand(),
                new FollowPath(r, paths.next()),
                new WaitCommand((long) SETTLE_BEFORE_SHOT_MS),
                markPath("Shoot 5"),
                new ConditionalCommand(
                        new InstantCommand(), // Recovery shot already taken.
                        shoot(),
                        () -> tipRecovery),


                markPath("shoot5ToFlower2"),
                new ParallelCommandGroup(
                        r.i.intakeUntilTopBall(),
                        new FollowPath(r, paths.next()
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.75)), .94)
                ),

                markPath("flower2ToShoot6"),
                new FollowPath(r, paths.next()),
                r.i.nectarDownCommand(),
                new WaitCommand((long) SETTLE_BEFORE_SHOT_MS),
                markPath("Shoot 6"),
                shoot(),
                new ParallelCommandGroup(
                        new SequentialCommandGroup(
                                new WaitCommand(300),
                                r.i.flowerUpCommand()
                                ),
                        markPath("shoot6ToPark"),
                        new FollowPath(r, paths.next())
                ),
                r.i.idleCommand(),

                new InstantCommand(() -> {
                    // Freeze the auto clock: the hold tail is not route time and should not count
                    // against the 30 s budget in telemetry.
                    r.pauseAutoTimer();
                    currentPathName = "Parked (holding until stop)";
                    if (!keepRunningAfterPaths) {
                        shooterControlEnabled = false;
                        r.s.stop();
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
                r.i.transferCommand(),
                new WaitCommand(1000)
        );
    }

    @Override
    public void init_loop() {
        scheduler.run();
        // Edge-triggered so one press is one toggle. Only r.a is read at runtime (allowedTagIds).
        if (gamepad1.triangle && !previousTriangle) {
            alliance = (alliance == Alliance.RED) ? Alliance.BLUE : Alliance.RED;
            r.a = alliance;
        }
        previousTriangle = gamepad1.triangle;

        if (gamepad1.right_trigger >= 0.5) {
            r.i.set(1, 0.6, Intake.BLOCKER_BLOCKED_POS);
        } else if (gamepad1.left_trigger >= 0.5) {
            r.i.set(-1, -1, Intake.BLOCKER_BLOCKED_POS);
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
        if (localizer != null) {
            localizer.stop();
        }
        if (r != null) {
            r.stop();
        }
    }
}
