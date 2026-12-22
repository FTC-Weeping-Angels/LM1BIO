package org.firstinspires.ftc.teamcode.Opmodes.testings;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.Config.Robot;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Localizer;
import org.firstinspires.ftc.teamcode.Util.Alliance;
import org.firstinspires.ftc.teamcode.Util.FieldTags;
import org.firstinspires.ftc.teamcode.Util.OpModeCommand;
import org.firstinspires.ftc.teamcode.Util.RayCasting;

import java.util.Arrays;
import java.util.List;

/**
 * Mirrors the {@code threetip} tip check: start scanning with {@link Localizer#start()}, wait for
 * frames, then evaluate {@link Localizer#isTipped(Localizer.Snapshot, int...)} in a
 * {@link ConditionalCommand} against the allowed tags for the current zone and alliance. Each
 * branch records the result instead of firing.
 *
 * <p>G1 Cross runs a check. G1 Triangle toggles alliance. G1 Square resets Pinpoint x/y to the
 * same preset as testingtele while keeping heading. Sticks drive. The camera is paused when the
 * command finishes.
 */
@Config
@TeleOp(name = "Limelight Tag Check", group = "Testing")
public class LimelightTagCheckTeleOp extends OpModeCommand {
    /** Alliance whose HIVE cluster bounds the allowed tag set, same rule as the autos. */
    public static boolean RED_ALLIANCE = true;
    /**
     * How long to scan before the check, so the poller has live frames (the auto gets this time
     * from its approach path plus settle). 300 ms is ~30 frames at the 100 Hz poll rate.
     */
    public static double FRAME_WAIT_MS = 300;
    /** Pinpoint x/y reset used by G1 Square, same preset as testingtele's Square. */
    public static double RELOCALIZE_X_IN = 38;
    public static double RELOCALIZE_Y_IN = 72;

    private Localizer localizer;
    private Localizer.Snapshot lastCheckSnapshot;
    private RayCasting zones;
    private Drivetrain drive;

    private boolean previousCross = false;
    private boolean previousTriangle = false;
    private boolean previousSquare = false;
    private boolean checking = false;

    private String relocalizeStatus = "not tried";
    private final ElapsedTime sinceRelocalize = new ElapsedTime();

    // All fields below come from the same snapshot.
    private boolean checked = false;
    private int tagsSeen = 0, tagsUsed = 0, tagsAllowed = 0;
    private List<Integer> idsSeen;
    private List<Integer> idsAllowed;
    private boolean tipped = false, frameValid = false, mt2 = false;
    private int pipeline = -1;
    private long ageAtCheckMs = -1;
    private final ElapsedTime sinceCheck = new ElapsedTime();

    @Override
    public void initialize() {
        reset(); // Drop anything left over from a previous mode.
        localizer = new Localizer(hardwareMap);
        localizer.setStartPose(15, 92.1, Math.toRadians(-90));
        zones = Robot.createFieldHalves();
        drive = new Drivetrain(hardwareMap);
        sinceCheck.reset();
        sinceRelocalize.reset();
    }

    @Override
    public void init_loop() {
        localizer.initLoop();
        telemetry.addLine("Press play, then G1 Cross to run a tag check.");
        telemetry.addLine("G1 Square: reset Pinpoint x/y to (38, 72), heading kept. Sticks drive.");
        telemetry.addLine("G1 Triangle toggles the alliance tag set.");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Same stick mapping as testingtele and LimelightReadTest.
        drive.drive(gamepad1.left_stick_y, gamepad1.left_stick_x,
                -gamepad1.right_stick_x * 0.9);

        localizer.update();
        zones.update(localizer.getX(), localizer.getY());

        Alliance alliance = RED_ALLIANCE ? Alliance.RED : Alliance.BLUE;
        final int[] allowedTags = FieldTags.forZone(zones.getFirstZoneId(), alliance);

        if (gamepad1.triangle && !previousTriangle) {
            RED_ALLIANCE = !RED_ALLIANCE;
        }
        previousTriangle = gamepad1.triangle;

        // Same x/y preset as testingtele's Square; heading is kept.
        if (gamepad1.square && !previousSquare && !checking) {
            localizer.setPose(RELOCALIZE_X_IN, RELOCALIZE_Y_IN, localizer.getHeading());
            localizer.update();
            relocalizeStatus = String.format("reset to (%.1f, %.1f), heading kept",
                    RELOCALIZE_X_IN, RELOCALIZE_Y_IN);
            sinceRelocalize.reset();
        }
        previousSquare = gamepad1.square;

        // Start scanning, wait for frames, evaluate, then pause. Ignore presses while checking.
        if (gamepad1.cross && !previousCross && !checking) {
            schedule(new SequentialCommandGroup(
                    new InstantCommand(() -> checking = true),
                    new InstantCommand(localizer::start),
                    new WaitCommand((long) FRAME_WAIT_MS),
                    // Same shape as threetip; each branch records the result.
                    new ConditionalCommand(
                            new InstantCommand(() -> record(true, allowedTags)),   // Tipped: auto would hold.
                            new InstantCommand(() -> record(false, allowedTags)),  // Not tipped: auto would shoot.
                            () -> {
                                lastCheckSnapshot = localizer.pollTags();
                                return !localizer.isTipped(lastCheckSnapshot, allowedTags);
                            }),
                    new InstantCommand(localizer::pause),
                    new InstantCommand(() -> checking = false)
            ));
        }
        previousCross = gamepad1.cross;

        run();

        telemetry.addLine("Limelight tag check (same rule as threetip)");
        telemetry.addData("G1 Cross", "check now");
        telemetry.addData("G1 Square", "reset x/y to (%.1f, %.1f)", RELOCALIZE_X_IN, RELOCALIZE_Y_IN);
        telemetry.addData("G1 Triangle", "toggle alliance (now %s)", RED_ALLIANCE ? "RED" : "BLUE");
        telemetry.addData("Pinpoint x / y (in)", "%.1f / %.1f", localizer.getX(), localizer.getY());
        telemetry.addData("Pinpoint heading (deg)", "%.1f", Math.toDegrees(localizer.getHeading()));
        telemetry.addData("Relocalize", relocalizeStatus);
        if (!relocalizeStatus.equals("not tried")) {
            telemetry.addData("Relocalized (s ago)", "%.1f", sinceRelocalize.seconds());
        }
        telemetry.addData("Zone", zones.isInside() ? zones.getZoneIds().toString() : "none");
        telemetry.addData("Allowed tags", Arrays.toString(allowedTags));

        if (checked) {
            telemetry.addLine();
            telemetry.addData("Checked (s ago)", "%.1f", sinceCheck.seconds());
            telemetry.addData("Can see tags", tagsSeen > 0 ? "YES" : "NO");
            telemetry.addData("Tipped (auto rule)", tipped ? "YES" : "NO");
            telemetry.addData("Auto would", tipped ? "HOLD shot" : "SHOOT");
            telemetry.addData("Tags seen", tagsSeen);
            telemetry.addData("Tags used (botpose)", tagsUsed);
            telemetry.addData("Tags in allowed set", tagsAllowed);
            telemetry.addData("Tag IDs", idsSeen);
            telemetry.addData("Allowed IDs seen", idsAllowed);
            telemetry.addData("Frame valid / MT2", frameValid + " / " + mt2);
            telemetry.addData("Pipeline / age at check (ms)", pipeline + " / " + ageAtCheckMs);
        } else {
            telemetry.addLine();
            telemetry.addData("Last check", checking ? "scanning..." : "none yet");
        }

        telemetry.update();
    }

    /**
     * Records the branch the auto's tip rule took. The condition already polled a fresh frame via
     * {@link Localizer#pollTags()}, so every value below belongs to that same frame.
     */
    private void record(boolean tippedResult, int[] allowedTags) {
        tipped = tippedResult;
        tagsSeen = localizer.getTagCount(lastCheckSnapshot);
        tagsUsed = localizer.getBotposeTagCount(lastCheckSnapshot);
        tagsAllowed = localizer.getTagCount(lastCheckSnapshot, allowedTags);
        idsSeen = localizer.getTagIds(lastCheckSnapshot);
        idsAllowed = localizer.getTagIds(lastCheckSnapshot, allowedTags);
        frameValid = localizer.isResultValid(lastCheckSnapshot);
        mt2 = localizer.hasMt2Result(lastCheckSnapshot);
        pipeline = localizer.getLastPipelineIndex(lastCheckSnapshot);
        ageAtCheckMs = localizer.getResultAgeMs(lastCheckSnapshot);
        checked = true;
        sinceCheck.reset();
    }

    @Override
    public void stop() {
        if (localizer != null) {
            localizer.stop();
        }
        if (drive != null) {
            drive.stop();
        }
        super.stop();
    }
}
