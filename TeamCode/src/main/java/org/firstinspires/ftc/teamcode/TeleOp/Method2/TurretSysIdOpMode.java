package org.firstinspires.ftc.teamcode.TeleOp.Method2;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog; // TODO: verify SDK import

import org.firstinspires.ftc.teamcode.TeleOp.HwMap;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * Turret system identification. Runs about 90 s and writes
 * /sdcard/FIRST/logs/turret_sysid_&lt;timestamp&gt;.csv for fit_turret_pid.py.
 *
 * BEFORE INIT: robot on blocks, turret centered by hand, cables slack. INIT zeroes the encoder
 * there, and every limit is measured from that point.
 *
 * Gamepad 1: A starts motion (after START). B aborts at any time.
 */
@TeleOp(name = "Turret SysID", group = "Tuning")
public class TurretSysIdOpMode extends LinearOpMode {

    // ---- Sampling ----
    private static final double SAMPLE_HZ = 100.0;
    private static final long PERIOD_NS = (long) (1e9 / SAMPLE_HZ);
    private static final String LOG_DIR = "/sdcard/FIRST/logs";

    // ---- Excitation (servo power, -1..1) ----
    private static final double[] SWEEP_POWERS = {0.03, 0.05, 0.08, 0.12, 0.16};
    private static final double[] STEP_POWERS = {0.20, 0.30, 0.45, 0.60, 0.80};
    /** Run 1 trains the model, run 2 checks it. Keep at 2 or more. */
    private static final int REPEATS = 2;
    private static final double SWEEP_SEC = 0.6;
    private static final double STEP_SEC = 0.7;
    private static final double COAST_SEC = 0.5;
    private static final double BREAKAWAY_RAMP_PER_SEC = 0.06;
    private static final double BREAKAWAY_MAX_POWER = 0.30;
    private static final double RAMP_PEAK_POWER = 0.45;
    private static final double RAMP_SEC = 1.4;

    // ---- One-servo direction check ----
    private static final double DIR_RAMP_PER_SEC = 0.25;
    private static final double DIR_MAX_POWER = 0.45;
    private static final double DIR_MOVE_DEG = 3.0;

    // ---- Return to start position between tests ----
    private static final double RECENTER_DEG_PER_SEC = 25.0;
    private static final double RECENTER_MAX_POWER = 0.35;
    private static final double RECENTER_TOL_DEG = 4.0;
    private static final double RECENTER_TIMEOUT_SEC = 8.0;

    // ---- Safety ----
    /** Tests end early here, well inside the abort limits. */
    private static final double TEST_TRAVEL_DEG =
            Math.min(110.0, 0.67 * Math.min(-TurretConfig.MIN_DEG, TurretConfig.MAX_DEG));
    /** Abort if the turret WILL cross a limit within this time at its current speed. */
    private static final double LIMIT_LOOKAHEAD_SEC = 0.08;
    private static final double MAX_DEG_PER_SEC = 1.6 * TurretConfig.THEORETICAL_MAX_DEG_PER_SEC;
    private static final double STALL_POWER = 0.30;
    private static final double STALL_DEG_PER_SEC = 3.0;
    private static final double STALL_SEC = 0.6;
    private static final double MAX_TEST_SEC = 240.0;

    private static final double TPD = TurretConfig.TICKS_PER_DEGREE;

    /** Thrown to unwind out of any test. The servos are already at neutral when it is thrown. */
    private static class AbortException extends Exception {
        AbortException(String reason) { super(reason); }
    }

    private final HwMap robot = new HwMap();
    private BufferedWriter log;
    private String logPath = "(not created)";

    private long startNs, nextNs, lastNs, lastTelemetryNs, stallStartNs;
    private double pos, vel;      // ticks, ticks/s
    private int overspeedSamples, samples, overruns;

    @Override
    public void runOpMode() {
        robot.Map(hardwareMap); // resets the turret encoder (intakeMain2 port)
        TurretConfig.configureServos(robot.turretservo1, robot.turretservo2);

        while (opModeInInit()) {
            pos = readTicks();
            telemetry.addLine("Turret centered and cables slack? If not: STOP, center it, INIT again.");
            telemetry.addLine("Sign check: turn turret CCW (from above). Angle must go UP.");
            telemetry.addData("Turret", "%.1f deg   (%.0f ticks)", pos / TPD, pos);
            telemetry.addData("Abort limits", "%.0f to %.0f deg", TurretConfig.MIN_DEG, TurretConfig.MAX_DEG);
            telemetry.update();
            sleep(50);
        }

        // Driver gate. START+A is the gamepad-binding chord, so it must not start motion.
        while (opModeIsActive() && !(gamepad1.a && !gamepad1.start)) {
            telemetry.addLine("Hands clear. Press A to START MOTION. B aborts at any time.");
            telemetry.addData("Turret", "%.1f deg", readTicks() / TPD);
            telemetry.update();
            sleep(20);
        }
        if (!opModeIsActive()) return;

        String result = "UNKNOWN";
        try {
            openLog();
            runAllTests();
            result = "COMPLETE";
        } catch (AbortException e) {
            result = "ABORT: " + e.getMessage();
        } catch (IOException e) {
            result = "ABORT: log file error: " + e.getMessage();
        } catch (RuntimeException e) {
            result = "ABORT: exception: " + e;
            throw e;
        } finally {
            // LinearOpMode.stop() is final, so this block does the stop() cleanup. Pressing STOP
            // interrupts this thread, and an interrupted thread can fail to send hardware
            // commands, so clear the flag, clean up, then restore it.
            boolean interrupted = Thread.interrupted();
            stopTurret();
            closeLog(result);
            showResult(result);
            if (interrupted) Thread.currentThread().interrupt();
        }

        while (opModeIsActive()) { // keep the result on screen
            showResult(result);
            sleep(100);
        }
    }

    // ==================================== Test sequence =====================================

    private void runAllTests() throws AbortException, IOException {
        startNs = System.nanoTime();
        nextNs = startNs;
        lastNs = 0;

        hold("ZERO", 0, 1.0);

        // Each servo alone must push the turret the way its command says.
        for (int dir = 1; dir >= -1; dir -= 2) {
            checkServo(1, dir);
            checkServo(2, dir);
        }

        recenter(0);
        for (double p : SWEEP_POWERS) {
            hold(name("SWEEP", 1, p, 0), p, SWEEP_SEC);
            hold("SETTLE", 0, 0.3);
            hold(name("SWEEP", -1, p, 0), -p, SWEEP_SEC);
            hold("SETTLE", 0, 0.3);
        }

        for (int r = 1; r <= REPEATS; r++) {
            breakaway(1, r);
            breakaway(-1, r);
        }

        for (int r = 1; r <= REPEATS; r++) {
            for (double p : STEP_POWERS) {
                step(1, p, r);
                step(-1, p, r);
            }
            smoothRamp(1, r);
            smoothRamp(-1, r);
        }
        recenter(0);
    }

    /** Ramps one servo until the turret moves, then checks the direction. */
    private void checkServo(int servo, int dir) throws AbortException, IOException {
        String phase = "DIR_S" + servo + (dir > 0 ? "_P" : "_N");
        double p0 = pos;
        double t0 = now();
        double power = 0;
        while (Math.abs(pos - p0) < DIR_MOVE_DEG * TPD) {
            power = DIR_RAMP_PER_SEC * (now() - t0);
            if (power > DIR_MAX_POWER) {
                abort("servo " + servo + " alone did not move the turret. Check its wiring, that it is in"
                        + " CONTINUOUS mode, and that the encoder is counting");
            }
            double cmd = dir * power;
            sample(phase, cmd, servo == 1 ? cmd : 0, servo == 2 ? cmd : 0);
        }
        if ((pos - p0) * dir < 0) {
            abort("servo " + servo + " drives the turret BACKWARDS. Flip SERVO" + servo
                    + "_REVERSED in TurretConfig");
        }
        hold("SETTLE", 0, 0.4);
    }

    /** Slow ramp from rest. The power where motion starts is the breakaway threshold. */
    private void breakaway(int dir, int run) throws AbortException, IOException {
        recenter(0);
        String phase = name("BREAK", dir, 0, run);
        double p0 = pos;
        double t0 = now();
        while (Math.abs(pos - p0) < 2.0 * TPD) {
            double power = BREAKAWAY_RAMP_PER_SEC * (now() - t0);
            if (power > BREAKAWAY_MAX_POWER) {
                abort("no motion up to power " + BREAKAWAY_MAX_POWER + ". Too much friction or a cable snag");
            }
            sample(phase, dir * power);
        }
        hold("SETTLE", 0, 0.4);
    }

    /** Starts on the far side so fast steps have room to reach a steady speed. */
    private void step(int dir, double power, int run) throws AbortException, IOException {
        recenter(-dir * TEST_TRAVEL_DEG / 2);
        double t0 = now();
        while (now() - t0 < STEP_SEC && hasRoom(dir)) {
            sample(name("STEP", dir, power, run), dir * power);
        }
        hold(name("COAST", dir, power, run), 0, COAST_SEC);
    }

    /** Smooth raised-cosine ramp up, then down. */
    private void smoothRamp(int dir, int run) throws AbortException, IOException {
        recenter(-dir * TEST_TRAVEL_DEG / 2);
        double t0 = now();
        double t;
        while ((t = now() - t0) < RAMP_SEC && hasRoom(dir)) {
            double power = RAMP_PEAK_POWER * 0.5 * (1 - Math.cos(2 * Math.PI * t / RAMP_SEC));
            sample(name(t < RAMP_SEC / 2 ? "RAMPUP" : "RAMPDN", dir, RAMP_PEAK_POWER, run), dir * power);
        }
        hold(name("COAST", dir, RAMP_PEAK_POWER, run), 0, COAST_SEC);
    }

    private void hold(String phase, double power, double seconds) throws AbortException, IOException {
        double t0 = now();
        while (now() - t0 < seconds) sample(phase, power);
        log.flush(); // only between tests, so file I/O never disturbs a measurement
    }

    /** Slowly drives to targetDeg by nudging power until the speed is about right, then stops. */
    private void recenter(double targetDeg) throws AbortException, IOException {
        double t0 = now();
        double power = 0;
        while (Math.abs(targetDeg - pos / TPD) > RECENTER_TOL_DEG) {
            if (now() - t0 > RECENTER_TIMEOUT_SEC) abort("could not return to " + targetDeg + " deg in time");
            int dir = targetDeg > pos / TPD ? 1 : -1;
            power += (vel * dir / TPD < RECENTER_DEG_PER_SEC ? 0.30 : -0.30) / SAMPLE_HZ;
            power = Math.max(0, Math.min(RECENTER_MAX_POWER, power));
            sample("RECENTER", dir * power);
        }
        hold("SETTLE", 0, 0.35);
    }

    /** False when the turret is about to leave the test zone in this direction. */
    private boolean hasRoom(int dir) {
        return dir * (pos + vel * 0.12) / TPD < TEST_TRAVEL_DEG;
    }

    // ================================ One fixed-rate sample ==================================

    private void sample(String phase, double cmd) throws AbortException, IOException {
        sample(phase, cmd, cmd, cmd);
    }

    /**
     * Waits for the next tick, reads the encoder, checks safety, THEN writes servos and logs.
     * In each CSV row the position was read just before that row's power was applied.
     */
    private void sample(String phase, double cmd, double cmd1, double cmd2)
            throws AbortException, IOException {
        long wait;
        while ((wait = nextNs - System.nanoTime()) > 0) {
            if (wait > 2_000_000L) sleep(1); else idle();
        }
        if (-wait > PERIOD_NS / 2) {      // running late: restart the schedule, do not rush to catch up
            overruns++;
            nextNs = System.nanoTime();
        }
        nextNs += PERIOD_NS;
        samples++;

        long before = System.nanoTime();
        double newPos = readTicks();
        long t = before + (System.nanoTime() - before) / 2; // middle of the encoder read
        vel = lastNs == 0 ? 0 : (newPos - pos) / ((t - lastNs) * 1e-9);
        pos = newPos;
        lastNs = t;

        checkSafety(t, cmd1, cmd2);

        TurretConfig.setServos(robot.turretservo1, robot.turretservo2, cmd1, cmd2);
        log.write(String.format(Locale.US, "%.3f,%s,%.5f,%.0f,%.2f,%.5f,%.5f\n",
                (t - startNs) * 1e-6, phase, cmd, pos, vel, cmd1, cmd2));

        if (t - lastTelemetryNs > 200_000_000L) {
            lastTelemetryNs = t;
            telemetry.addData("Phase", phase);
            telemetry.addData("Turret", "%.1f deg   %.0f deg/s", pos / TPD, vel / TPD);
            telemetry.addLine("B = ABORT");
            telemetry.update();
        }
    }

    private void checkSafety(long t, double cmd1, double cmd2) throws AbortException {
        if (!opModeIsActive()) abort("OpMode stopped");
        if (gamepad1.b) abort("driver pressed B");
        if ((t - startNs) * 1e-9 > MAX_TEST_SEC) abort("test took too long");

        double predicted = pos + vel * LIMIT_LOOKAHEAD_SEC;
        if (Math.min(pos, predicted) <= TurretConfig.MIN_TICKS
                || Math.max(pos, predicted) >= TurretConfig.MAX_TICKS) {
            abort(String.format(Locale.US, "travel limit (%.1f deg, %.0f deg/s)", pos / TPD, vel / TPD));
        }

        // Two samples in a row, so one bad timestamp cannot end the test.
        overspeedSamples = Math.abs(vel) > MAX_DEG_PER_SEC * TPD ? overspeedSamples + 1 : 0;
        if (overspeedSamples >= 2) {
            abort(String.format(Locale.US, "speed spike %.0f deg/s. Check encoder, GEAR_RATIO and"
                    + " SERVO_NO_LOAD_RPM", vel / TPD));
        }

        boolean stalled = Math.min(Math.abs(cmd1), Math.abs(cmd2)) >= STALL_POWER
                && Math.abs(vel) < STALL_DEG_PER_SEC * TPD;
        if (!stalled) stallStartNs = t;
        if ((t - stallStartNs) * 1e-9 > STALL_SEC) {
            abort("stalled. Check for a snag, a stripped gear, or a servo not in CONTINUOUS mode");
        }
    }

    private void abort(String reason) throws AbortException {
        stopTurret();
        throw new AbortException(reason);
    }

    // ======================================= Helpers =========================================

    private double readTicks() {
        return TurretConfig.ENCODER_SIGN * robot.intakeMain2.getCurrentPosition();
    }

    private void stopTurret() {
        TurretConfig.setServos(robot.turretservo1, robot.turretservo2, 0, 0);
    }

    private double now() { return System.nanoTime() * 1e-9; }

    /** Phase names look like STEP_P_0.30_R1. fit_turret_pid.py depends on this format. */
    private static String name(String kind, int dir, double power, int run) {
        String s = kind + (dir > 0 ? "_P" : "_N");
        if (power > 0) s += String.format(Locale.US, "_%.2f", power);
        if (run > 0) s += "_R" + run;
        return s;
    }

    private void openLog() throws IOException {
        File dir = new File(LOG_DIR);
        if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("cannot create " + LOG_DIR);
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        File file = new File(dir, "turret_sysid_" + stamp + ".csv");
        logPath = file.getAbsolutePath();
        log = new BufferedWriter(new FileWriter(file), 1 << 16);
        log.write("timestamp_ms,phase,cmd_power,pos_ticks,vel_ticks_per_sec,servo1_cmd,servo2_cmd\n");
        log.write(String.format(Locale.US, "# ticks_per_degree=%.6f\n", TPD));
        log.write(String.format(Locale.US, "# battery_volts=%.2f\n", robot.voltageSensor.getVoltage()));
        log.flush();
    }

    private void closeLog(String result) {
        if (log == null) return;
        try {
            log.write("# result=" + result.replace('\n', ' ') + "\n");
            log.write("# samples=" + samples + " overruns=" + overruns + "\n");
        } catch (IOException e) {
            RobotLog.ee("TurretSysId", "could not finish log: " + e);
        } finally {
            try { log.close(); } catch (IOException e) { RobotLog.ee("TurretSysId", "close failed: " + e); }
            log = null;
        }
        RobotLog.ii("TurretSysId", result + "  file=" + logPath);
    }

    private void showResult(String result) {
        telemetry.addData("Result", result);
        telemetry.addData("Log file", logPath);
        telemetry.addData("Samples", "%d (%d late)", samples, overruns);
        telemetry.update();
    }
}
