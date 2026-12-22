package org.firstinspires.ftc.teamcode.Opmodes.testings;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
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
 * Command-based one-shot Limelight check. Mirrors the {@code threetip} tip detection: start
 * scanning with {@link Localizer#pollLimelight()}, let frames arrive, then evaluate
 * {@link Localizer#isTipped(int...)} as the condition of a {@link ConditionalCommand} (the same
 * hold/shoot shape as the auto) against the allowed tag set the auto uses
 * ({@link FieldTags#forZone} from the current zone + alliance). Each branch records the result
 * instead of firing.
 *
 * <p>G1 Cross runs a check. G1 Triangle toggles the alliance tag set. G1 Square resets Pinpoint
 * x/y to the same preset {@code testingtele} uses, keeping the current heading. Sticks drive.
 * Nothing polls the camera outside a check, and it is paused again when the command finishes,
 * exactly like the auto.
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
    private RayCasting zones;
    private Drivetrain drive;

    private boolean previousCross = false;
    private boolean previousTriangle = false;
    private boolean previousSquare = false;
    private boolean checking = false;

    // Last x/y reset result.
    private String relocalizeStatus = "not tried";
    private final ElapsedTime sinceRelocalize = new ElapsedTime();

    // Snapshot of the last check, all read from the same frame.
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
        reset(); // drop anything left over from a previous mode
        localizer = new Localizer(hardwareMap);
        zones = Robot.createFieldHalves();
        drive = new Drivetrain();
        drive.init(hardwareMap);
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
    public void start() {
        localizer.setPipeline(9);
    }

    @Override
    public void loop() {
        // Mecanum drive, same stick mapping as testingtele/LimelightReadTest.
        drive.Speed = gamepad1.left_stick_y;  // inverted forward/backward
        drive.Strafe = gamepad1.left_stick_x;
        drive.Turn = -gamepad1.right_stick_x * 0.9;
        drive.leftFrontPower = Range.clip(drive.Speed - drive.Strafe + drive.Turn, -1, 1);
        drive.rightFrontPower = Range.clip(drive.Speed + drive.Strafe - drive.Turn, -1, 1);
        drive.leftRearPower = Range.clip(drive.Speed + drive.Strafe + drive.Turn, -1, 1);
        drive.rightRearPower = Range.clip(drive.Speed - drive.Strafe - drive.Turn, -1, 1);
        drive.updateMotorPowers();

        localizer.update();
        zones.update(localizer.getX(), localizer.getY());

        Alliance alliance = RED_ALLIANCE ? Alliance.RED : Alliance.BLUE;
        final int[] allowedTags = FieldTags.forZone(zones.getFirstZoneId(), alliance);

        if (gamepad1.triangle && !previousTriangle) {
            RED_ALLIANCE = !RED_ALLIANCE;
        }
        previousTriangle = gamepad1.triangle;

        // Quick x/y reset, same preset as testingtele's Square. Heading is left alone.
        if (gamepad1.square && !previousSquare && !checking) {
            localizer.setPose(RELOCALIZE_X_IN, RELOCALIZE_Y_IN, localizer.getHeading());
            localizer.update();
            relocalizeStatus = String.format("reset to (%.1f, %.1f), heading kept",
                    RELOCALIZE_X_IN, RELOCALIZE_Y_IN);
            sinceRelocalize.reset();
        }
        previousSquare = gamepad1.square;

        // One-shot check, same lifecycle as the auto: start scanning, wait for frames, evaluate,
        // then pause again. Ignore presses while a check is already running.
        if (gamepad1.cross && !previousCross && !checking) {
            schedule(new SequentialCommandGroup(
                    new InstantCommand(() -> checking = true),
                    new InstantCommand(localizer::pollLimelight),
                    new WaitCommand((long) FRAME_WAIT_MS),
                    // Same shape as threetip: isTipped() is the condition, each branch records it.
                    new ConditionalCommand(
                            new InstantCommand(() -> record(true, allowedTags)),   // tipped -> auto holds
                            new InstantCommand(() -> record(false, allowedTags)),  // not tipped -> auto shoots
                            () -> !localizer.isTipped(allowedTags)),
                    new InstantCommand(localizer::pauseLimelight),
                    new InstantCommand(() -> checking = false)
            ));
        }
        previousCross = gamepad1.cross;

        run(); // CommandScheduler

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
     * {@link Localizer#isTipped(int...)}, so every value below belongs to that same frame.
     */
    private void record(boolean tippedResult, int[] allowedTags) {
        tipped = tippedResult;
        tagsSeen = localizer.getTagCount();
        tagsUsed = localizer.getBotposeTagCount();
        tagsAllowed = localizer.getTagCount(allowedTags);
        idsSeen = localizer.getTagIds();
        idsAllowed = localizer.getTagIds(allowedTags);
        frameValid = localizer.isResultValid();
        mt2 = localizer.hasMt2Result();
        pipeline = localizer.getLastPipelineIndex();
        ageAtCheckMs = localizer.getResultAgeMs();
        checked = true;
        sinceCheck.reset();
    }

    @Override
    public void stop() {
        // A command interrupted mid-sequence would leave the camera polling.
        if (localizer != null) localizer.pauseLimelight();
        if (drive != null) {
            drive.leftFrontPower = 0;
            drive.rightFrontPower = 0;
            drive.leftRearPower = 0;
            drive.rightRearPower = 0;
            drive.updateMotorPowers();
        }
        super.stop();
    }
}
