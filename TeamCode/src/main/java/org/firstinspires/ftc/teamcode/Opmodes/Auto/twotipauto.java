package org.firstinspires.ftc.teamcode.Opmodes.Auto;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.Config.Robot;
import org.firstinspires.ftc.teamcode.Config.Commands.FollowPath;
import org.firstinspires.ftc.teamcode.Config.Paths.twotip;
import org.firstinspires.ftc.teamcode.Config.Subsystems.shootersauce;
import org.firstinspires.ftc.teamcode.Util.Alliance;
import org.firstinspires.ftc.teamcode.Util.OpModeCommand;



@Autonomous(name = "2tipauto" , group = "Autonomous")
@Config
public class twotipauto extends OpModeCommand {

    public static double SHOOTER_TARGET_VELOCITY_TICKS_PER_SEC = 1720;
    public static double SHOOTER_HOOD_POSITION = 0.9;


    double looptime = 0;
    ElapsedTime looptimer = new ElapsedTime();
    Robot r;
    private shootersauce shooter;
    private boolean shooterControlEnabled = false;
    CommandScheduler scheduler;
    public static double distanceINCH;

    @Override
    public void initialize() {
        r = new Robot(hardwareMap, Alliance.BLUE);
        shooter = new shootersauce(hardwareMap);
        shooterControlEnabled = false;
        shooter.sethoodPosition(SHOOTER_HOOD_POSITION);
        twotip paths = new twotip(r);
        r.f.setPose(paths.startPose);
        r.f.update();
        r.i.flowerup();
        r.i.nectarup();
        scheduler = CommandScheduler.getInstance();
        scheduler.reset();
        scheduler = CommandScheduler.getInstance();

        scheduler.schedule(
                new RunCommand(() -> r.periodic(false)),
                new RunCommand(() -> {
                    if (shooterControlEnabled) {
                        shooter.shooterspeed();
                    }
                }),
                new SequentialCommandGroup(

                        shooter.setvelo(SHOOTER_TARGET_VELOCITY_TICKS_PER_SEC),
                        new InstantCommand(() -> shooterControlEnabled = true),
                        r.t.autoTurretAngle(-94),
                        r.i.flowerup(),
                        r.i.nectarup(),
                        r.s.sethood(0.775),
                        r.s.setvelo(1225),
                        /// /
                        //TODO: TUNE CHARGEUP TIME
                        new WaitCommand(500),
                        r.i.transfer(),
                        new WaitCommand(500),
                        new ParallelCommandGroup(
                                r.i.intakeUntilTopBall(),
                                new FollowPath(r, paths.next()) // preload to garden pickup
                        ),
                        new WaitCommand(200),
                        r.t.autoTurretAngle(-148),
                        r.s.setvelo(1215),
                        new FollowPath(r, paths.next()), //gotohptoshoot
                        //r.i.idle(),
                        r.s.sethood(0.815),

                        //shoot1spike

                        new WaitCommand(300),
                        r.i.transfer(),
                        new WaitCommand(900),
                        r.i.flowerdown(),
                        shooter.setvelo(1200),
                        r.s.sethood(0.81),
                        new WaitCommand(400),

                        new ParallelCommandGroup(
                                r.i.intakeUntilTopBall(),
                                new FollowPath(r, paths.next(), 0.99) // intake HP flower
                        ),

                        r.t.autoTurretAngle(-148),
                        new WaitCommand(350),
                        r.i.transfer(),
                        new WaitCommand(400),
                        r.i.idle(),


                        new ParallelCommandGroup(
                                r.i.intakeUntilTopBall(),
                                new FollowPath(r, paths.next(), .99) // intake garden flower
                        ),
                        new WaitCommand(800),
                        r.t.autoTurretAngle(51.9),
                        shooter.setvelo(1205),
                        r.s.sethood(0.79),
                        new FollowPath(r, paths.next()), //shootgardenflower
                        // shoot

                        new WaitCommand(50),
                        r.i.transfer(),
                        new WaitCommand(600),

                        r.t.autoTurretAngle(0),
                        r.i.idle(),
                        r.i.nectardown(),
                        new FollowPath(r, paths.next()), //park
                        r.i.flowerup(),
                        new InstantCommand(() -> {
                            shooterControlEnabled = false;
                            shooter.stopShooter();
                        })

                )
        );
    }

    @Override
    public void loop() {
        scheduler.run();
        r.i.updateBallDetectionLed();
        telemetry.addData("x", r.f.pose().x());
        telemetry.addData("y", r.f.pose().y());
        telemetry.addData("heading", Math.toDegrees(r.f.pose().heading()));
        telemetry.addData("shooter target (ticks/s)", shooter.getTargetVelocity());
        telemetry.addData("shooter measured (ticks/s)", shooter.getbottomshooter().getVelocity());
        telemetry.addData("shooter motor power", shooter.getbottomshooter().getPower());
        telemetry.addData("shooter hood position", shooter.gethood().getPosition());
        telemetry.addData("tvalue", r.f.parametricCompletion());

        telemetry.update();
    }

    @Override
    public void stop() {
        super.stop();
        if (shooter != null) {
            shooterControlEnabled = false;
            shooter.stopShooter();
        }
    }

}
