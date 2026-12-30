package org.firstinspires.ftc.teamcode.Opmodes.testings;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Config.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Util.FieldTags;

@TeleOp(name = "Turret Position Test", group = "Testing")
public class TurretPositionTest extends LinearOpMode {
    private static final double ANGLE_STEP_DEG = 1;

    @Override
    public void runOpMode() {
        Turret turret = new Turret(hardwareMap, true);
        turret.setMode(Turret.Mode.fixed);
        Turret.MANUAL_TARGET_ANGLE_DEG = 0;

        boolean previousUp = false;
        boolean previousDown = false;
        boolean previousLeft = false;
        boolean previousRight = false;
        boolean previousA = false;

        telemetry.addLine("D-pad up/down: +/-1 deg; left/right: +/-15 deg; A: zero");
        telemetry.addLine("You can also edit Turret.MANUAL_TARGET_ANGLE_DEG in FTC Dashboard.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.dpad_up && !previousUp) {
                Turret.MANUAL_TARGET_ANGLE_DEG += ANGLE_STEP_DEG;
            }
            if (gamepad1.dpad_down && !previousDown) {
                Turret.MANUAL_TARGET_ANGLE_DEG -= ANGLE_STEP_DEG;
            }
            if (gamepad1.dpad_right && !previousRight) {
                Turret.MANUAL_TARGET_ANGLE_DEG += 15.0;
            }
            if (gamepad1.dpad_left && !previousLeft) {
                Turret.MANUAL_TARGET_ANGLE_DEG -= 15.0;
            }
            if (gamepad1.a && !previousA) {
                Turret.MANUAL_TARGET_ANGLE_DEG = 0;
            }

            previousUp = gamepad1.dpad_up;
            previousDown = gamepad1.dpad_down;
            previousLeft = gamepad1.dpad_left;
            previousRight = gamepad1.dpad_right;
            previousA = gamepad1.a;

            double target = Range.clip(Turret.MANUAL_TARGET_ANGLE_DEG,
                    -185, 185);
            Turret.MANUAL_TARGET_ANGLE_DEG = target;
            turret.setTargetDegrees(target);
            turret.update();

            telemetry.addData("Target angle", "%.1f deg", target);
            telemetry.addData("Servo position", "%.3f", turret.getServoPosition());
            telemetry.update();
        }
        FieldTags.setBlueFlip(false);
    }
}
