package org.firstinspires.ftc.teamcode.TeleOp.Method2;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.TeleOp.HwMap;

/**
 * Low-angle check of the pasted gains. Robot on blocks, turret centered before INIT.
 *
 * Gamepad 1: HOLD right bumper to enable (release = stop). D-pad left = +10 deg, right = -10 deg,
 * down = 0. Go back to 0 between steps, then compare the numbers with the "10 deg" line from
 * fit_turret_pid.py.
 */
@TeleOp(name = "Turret Step Test", group = "Tuning")
public class TurretStepTestOpMode extends LinearOpMode {
    private static final double STEP_DEG = 10.0;
    /** If error grows past this, something is wrong (usually a sign). Latches off until re-INIT. */
    private static final double FAULT_ERROR_DEG = STEP_DEG * 2.5;

    @Override
    public void runOpMode() {
        HwMap robot = new HwMap();
        robot.Map(hardwareMap);
        TurretConfig.configureServos(robot.turretservo1, robot.turretservo2);
        TurretController turret = new TurretController();
        double tpd = TurretConfig.TICKS_PER_DEGREE;

        telemetry.addLine("Turret centered? HOLD right bumper to enable. D-pad left/right/down.");
        if (TurretController.KP == 0) telemetry.addLine("NO GAINS PASTED: the turret will not move.");
        telemetry.update();
        waitForStart();

        double target = 0, start = 0, stepTime = 0, overshoot = 0, lastOutside = 0;
        int exits = 0;
        boolean inside = true, enabled = false, fault = false;

        try {
            while (opModeIsActive()) {
                double now = getRuntime();
                int raw = robot.intakeMain2.getCurrentPosition();
                double posDeg = TurretConfig.ENCODER_SIGN * raw / tpd;

                double request = gamepad1.dpad_left ? STEP_DEG : gamepad1.dpad_right ? -STEP_DEG
                        : gamepad1.dpad_down ? 0 : target;
                boolean enable = gamepad1.right_bumper && !fault;
                if (request != target || (enable && !enabled)) {
                    target = request;
                    start = posDeg;
                    stepTime = now;
                    lastOutside = now;
                    overshoot = 0;
                    exits = 0;
                    inside = false;
                }
                if (enable && !enabled) turret.reset();
                enabled = enable;

                double error = target - posDeg;
                if (enabled && Math.abs(error) > FAULT_ERROR_DEG) {
                    fault = true;
                    enabled = false;
                }
                double power = enabled ? turret.update(target, 0.0, raw) : 0;
                TurretConfig.setServos(robot.turretservo1, robot.turretservo2, power, power);

                if (enabled) {
                    overshoot = Math.max(overshoot, -error * Math.signum(target - start));
                    boolean nowInside = Math.abs(error) <= TurretController.SETTLE_EXIT_DEG;
                    if (!nowInside) lastOutside = now;
                    if (inside && !nowInside) exits++;
                    inside = nowInside;
                }

                if (fault) telemetry.addLine("FAULT: error too large. Check signs, then re-INIT.");
                telemetry.addData("Target / actual", "%.1f / %.2f deg", target, posDeg);
                telemetry.addData("Error (final = steady state)", "%.2f deg", error);
                telemetry.addData("Overshoot", "%.2f deg", overshoot);
                telemetry.addData("Settling time", "%.2f s", lastOutside - stepTime);
                telemetry.addData("Left tolerance after settling (want 0)", exits);
                telemetry.addData("Power", "%.3f", power);
                telemetry.update();
            }
        } finally {
            boolean interrupted = Thread.interrupted(); // see TurretSysIdOpMode
            TurretConfig.setServos(robot.turretservo1, robot.turretservo2, 0, 0);
            if (interrupted) Thread.currentThread().interrupt();
        }
    }
}
