package org.firstinspires.ftc.teamcode.Opmodes.Tele;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Config.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Util.RobotConstants;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;

@TeleOp(name = "Turret Position Test", group = "Testing")
public class TurretPositionTest extends LinearOpMode {
    private static final double ANGLE_STEP_DEG = 5.0;

    @Override
    public void runOpMode() {
        Turret turret = new Turret(hardwareMap, 0);
        turret.stopTrack();

        boolean previousUp = false;
        boolean previousDown = false;
        boolean previousLeft = false;
        boolean previousRight = false;
        boolean previousA = false;

        telemetry.addLine("D-pad up/down: +/-5 deg; left/right: +/-15 deg; A: zero");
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
                    RobotConstants.getTurretSoftMinDeg(), RobotConstants.getTurretSoftMaxDeg());
            Turret.MANUAL_TARGET_ANGLE_DEG = target;
            turret.setManualTargetAngle(target);

            double voltage = 12.0;
            if (!hardwareMap.getAll(LynxModule.class).isEmpty()) {
                voltage = hardwareMap.getAll(LynxModule.class).get(0)
                        .getInputVoltage(VoltageUnit.VOLTS);
            }
            turret.update(0, 0, 0, 0, voltage);

            telemetry.addData("Target angle", "%.1f deg", target);
            telemetry.addData("Encoder angle", "%.1f deg", turret.getCurrentAngle());
            telemetry.addData("PID error", "%.1f deg", turret.dbg_pidError);
            telemetry.addData("PID output", "%.3f", turret.dbg_pidOutput);
            telemetry.addData("Servo power", "%.3f", turret.dbg_commandedPower);
            telemetry.addData("elcvolts", turret.volts());
            telemetry.update();
        }

        turret.stop();
    }
}
