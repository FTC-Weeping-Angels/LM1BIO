package org.firstinspires.ftc.teamcode.Opmodes.Auto;

import android.util.Pair;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.Config.Commands.FollowPath;
import org.firstinspires.ftc.teamcode.Config.Paths.GardenTestPaths;
import org.firstinspires.ftc.teamcode.Config.Robot;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Control.LookUpTable;
import org.firstinspires.ftc.teamcode.Util.Alliance;
import org.firstinspires.ftc.teamcode.Util.OpModeCommand;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Garden Path Test", group = "Autonomous")
@Config
public class GardenPathTestAuto extends OpModeCommand {
    public static boolean debug = false;
    private static final double HIVE_SELECTION_Y_IN = 70.75;
    private static final double STARTING_SHOOTER_HOOD_POSITION = 0.9;

    private Robot r;
    private CommandScheduler scheduler;
    private GardenTestPaths paths;
    private final LookUpTable shooterTable = new LookUpTable();
    private boolean shooterControlEnabled;
    private double shooterDistance;
    private double shooterTargetVelocity;
    private String currentPathName = "Preload to Shoot 1";

    @Override
    public void initialize() {
        r = new Robot(hardwareMap, Alliance.BLUE);
        r.s.stopShooter();
        paths = new GardenTestPaths();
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
                    shooterDistance = r.t.distanceToGoal(
                            r.f.pose().x(), r.f.pose().y());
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
                new WaitCommand(800),
                markPath("Shoot 1"),
                shoot(), // Shoot preload at the Shoot 1 pose.
                markPath("shoot1ToGarden"),
                new ParallelCommandGroup(
                        r.i.intake(),
                        new FollowPath(r, paths.next()
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.9)))
                ),
                new WaitCommand(200),
                markPath("gardenToShoot2"),
                new FollowPath(r, paths.next()),
                new WaitCommand(600),
                // Shoot 2 is intentionally skipped.
                markPath("shoot2ToCrossShoot3"),
                new FollowPath(r, paths.next()),
                new WaitCommand(400),
                new WaitCommand(300),
                markPath("Shoot 3"),
                r.i.flowerdown(),
                shoot(),
                markPath("shoot3ToFlower"),
                new ParallelCommandGroup(
                        r.i.intakeUntilTopBall(),
                        new FollowPath(r, paths.next()
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.50)), .99)
                ),
                new WaitCommand(1100),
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
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.75)), .99)
                ),
                new WaitCommand(400),
                markPath("allianceToBack2"),
                new FollowPath(r, paths.next()),
                markPath("back2ToShoot5"),
                new FollowPath(r, paths.next()),
                new WaitCommand(600),
                markPath("Shoot 5"),
                shoot(),
                markPath("shoot5ToAlign2"),
                r.i.flowerdown(),
                new FollowPath(r, paths.next()),
                markPath("align2ToFlower2"),
                new ParallelCommandGroup(
                        r.i.intakeUntilTopBall(),
                        new FollowPath(r, paths.next()
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.75)), .99)
                ),
                new WaitCommand(500),
                markPath("flower2ToShoot6"),
                new FollowPath(r, paths.next()),
                new WaitCommand(600),
                markPath("Shoot 6"),
                shoot(),
                r.i.flowerup(),
                markPath("shoot6ToPark"),
                new FollowPath(r, paths.next()),
                r.i.idle(),
                new InstantCommand(() -> {
                    shooterControlEnabled = false;
                    r.s.stopShooter();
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
