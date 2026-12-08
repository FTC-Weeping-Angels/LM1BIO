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
    private String currentPathName = "Preload shot";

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
                new RunCommand(() -> r.periodic(false)),
                new RunCommand(() -> {
                    r.t.setTargetingHpHive(r.f.pose().y() >= HIVE_SELECTION_Y_IN);
                    shooterDistance = r.t.distanceToGoal(
                            r.f.pose().x(), r.f.pose().y());
                    shooterTargetVelocity = shooterTable.getRPM(shooterDistance);
                    r.s.getTargetRPM(shooterTargetVelocity);
                    if (shooterControlEnabled) {
                        r.s.shooterspeed();
                    }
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
        shooterControlEnabled = true;
        scheduler.schedule(new SequentialCommandGroup(
                markPath("Preload shot"),
                //TODO: TUNE CHARGEUP TIME
                new WaitCommand(500),
                shoot(), // Shoot preload at the start pose.
                markPath("preloadShoot1ToGarden"),
                new ParallelCommandGroup(
                        r.i.intake(),
                        new FollowPath(r, paths.next().with(Constants.foresightConfig.maxPathSpeed.at(0.75))) // Intake while moving to the garden.
                ),
                new WaitCommand(400),
                markPath("gardenToShoot2"),
                new FollowPath(r, paths.next()),
                new WaitCommand(600),
                // Shoot at Shoot 2 is intentionally disabled for now.
                // shoot(),
                markPath("shoot2ToCross"),
                new FollowPath(r, paths.next()),
                new WaitCommand(400),
                markPath("crossToShoot3"),
                new FollowPath(r, paths.next()),
                new WaitCommand(300),
                markPath("Shoot 3"),
                r.i.flowerdown(),
                shoot(), // Shoot at Shoot 3.
                markPath("shoot3ToFlowerShoot4"),
                new ParallelCommandGroup(
                        r.i.intakeUntilTopBall(),
                        new FollowPath(r, paths.next()
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.50)),
                                .99) // Shoot 3 to Flower Shoot 4.
                ),
                new WaitCommand(1100),
                markPath("Shoot 4"),
                shoot(), // Shoot at Shoot 4.
                markPath("shoot4ToBack"),
                new FollowPath(r, paths.next()),
                r.i.flowerup(),
                new WaitCommand(200),
                markPath("backToAlliance"),
                new ParallelCommandGroup(
                        r.i.intake(),
                        new FollowPath(r, paths.next()
                                .with(Constants.foresightConfig.maxPathSpeed.at(.75)),
                                .99) // Turn intake on while moving back to alliance.
                ),
                new WaitCommand(400),
                markPath("allianceToBack2"),
                new FollowPath(r, paths.next()),
                markPath("back2ToShoot5"),
                new FollowPath(r, paths.next()),
                new WaitCommand(600),
                markPath("Shoot 5"),
                shoot(), // Shoot at Shoot 5.
                markPath("shoot5ToPark"),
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
                new WaitCommand(600)
        );
    }

    @Override
    public void init_loop() {
        scheduler.run();
    }

    @Override
    public void loop() {
        scheduler.run();
        r.i.updateBallDetectionLed();
        telemetry.clearAll();
        telemetry.addData("path", currentPathName);
        telemetry.addData("x", r.f.pose().x());
        telemetry.addData("y", r.f.pose().y());
        telemetry.addData("heading", Math.toDegrees(r.f.pose().heading()));
        telemetry.addData("path finished", "%.1f%%", r.f.parametricCompletion() * 100.0);
        if (debug) {
            telemetry.addData("shooter control", shooterControlEnabled ? "ON" : "OFF");
            telemetry.addData("shooter distance", shooterDistance);
            telemetry.addData("LUT target (ticks/s)", shooterTargetVelocity);
            telemetry.addData("bottom measured (ticks/s)", r.s.getbottomshooter().getVelocity());
            telemetry.addData("front measured (ticks/s)", r.s.getfrontshooter().getVelocity());
            telemetry.addData("bottom shooter power", r.s.getbottomshooter().getPower());
            telemetry.addData("front shooter power", r.s.getfrontshooter().getPower());
            telemetry.addData("hood position", r.s.gethood().getPosition());
            telemetry.addData("turret target hive", r.t.getTargetName());
            telemetry.addData("turret target angle", r.t.getTargetAngle());
            telemetry.addData("turret servo position", r.t.getServoPosition());
            telemetry.addData("flower position", r.i.getDropdown().getPosition());
            telemetry.addData("nectar position", r.i.getNectarPosition());
            telemetry.addData("blocker position", r.i.getstopper().getPosition());
            telemetry.addData("top ball sensor", r.i.topball().getState());
        }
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
