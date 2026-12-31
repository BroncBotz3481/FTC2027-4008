package org.firstinspires.ftc.teamcode.TeleOp.Method2;

import com.qualcomm.robotcore.util.Range;

/**
 * Turret position controller: PID + kS/kV/kA feedforward.
 *
 * Units: position in encoder ticks, speed in ticks/s, time in seconds, output in servo power.
 * fit_turret_pid.py simulates this algorithm except KS_TRACK. If you change the math here, change
 * simulate() there too, or its predictions no longer apply.
 */
public class TurretController {

    // ======== PASTE THE BLOCK PRINTED BY fit_turret_pid.py HERE ========
    // Tuned on a model fitted to the SysID log. Re-check with Turret Step Test after any change.
    public static double KP = 0.0002228;                 // power per tick
    public static double KI = 0.00009053;                 // power per (tick * s)
    public static double KD = 0.00002856;                 // power per (tick/s), acts on MEASURED speed
    public static double KS = 0.0005;                 // power, friction while moving
    public static double KS_STATIC = 0.0563;          // power, friction at rest (breakaway)
    public static double STALL_RATE = 0.044;         // power per s, added only while stuck off target
    public static double KV = 0.00001758;                 // power per (tick/s)
    public static double KA = 0.000002681;                 // power per (tick/s^2), includes delay compensation
    public static double OUTPUT_LIMIT = 0.14;       // power where the servos reach full speed
    public static double I_MAX = 0.06;              // power, cap on the integral and on the stall ramp
    public static double VEL_FILTER_SEC = 0.01;
    public static double I_ZONE_DEG = 4.0;
    public static double SETTLE_ENTER_DEG = 1.125;
    public static double SETTLE_EXIT_DEG = 2.5;
    // ===================================================================

    /** Power that cancels friction while following a MOVING target. No effect on a still target. */
    public static double KS_TRACK = 0.038;
    /** KS_TRACK fades in up to this target speed, so sensor noise near zero does nothing. */
    private static final double KS_TRACK_FULL_DEG_PER_SEC = 15.0;

    /** Extra friction power while still short of the target, so it does not stop early and hop. */
    public static double KS_FAR = 0.03;
    /** Same as STALL_RATE, but used while stuck far from the target. */
    public static double STALL_RATE_FAR = 0.30;
    /** The two values above fade in between these errors. Closer than FAR_START_DEG they do nothing. */
    public static double FAR_START_DEG = 3.0, FAR_FULL_DEG = 6.0;

    /** Power limit for big moves. OUTPUT_LIMIT still applies near a still target. */
    public static double FAST_LIMIT = 0.36;
    /** The limit rises from OUTPUT_LIMIT to FAST_LIMIT between these errors... */
    public static double FAST_START_DEG = 20.0, FAST_FULL_DEG = 60.0;
    /** ...or as the target speed approaches this. */
    private static final double FAST_FULL_RATE_DEG_PER_SEC = 400.0;

    private static final double TPD = TurretConfig.TICKS_PER_DEGREE;
    /** A longer gap than this means the loop stalled, so restart instead of using a bad derivative. */
    private static final double MAX_DT_SEC = 0.15;
    /** Below this speed a target counts as still, and so does the turret. */
    private static final double MOVING_DEG_PER_SEC = 3.0;
    private static final double SETTLE_SPEED_DEG_PER_SEC = 5.0;
    /** Smoothing for update() without a known turn rate. */
    private static final double RATE_FILTER_SEC = 0.05;
    /** Smoothing for target acceleration (KA). Short, so quick stick taps are followed right away. */
    private static final double ACCEL_FILTER_SEC = 0.01;
    /** Only switch to the other 360-degree equivalent if it is closer by this much. */
    private static final double WRAP_HYSTERESIS_DEG = 30.0;
    /** Wait at the end of travel until the target is this far past it, then swing around. */
    private static final double SEAM_WAIT_DEG = 3.0;

    private double lastTime = Double.NaN, lastPos, vel, integral, stallBoost, lastVelRef, accelRef;
    private double lastTurnAngle, estimatedRate;
    private double targetDeg = Double.NaN;
    private double errorTicks;
    private boolean settled, reachable;

    /** Call when tracking is switched on, or after any other code has driven the turret. */
    public void reset() {
        lastTime = Double.NaN;
        targetDeg = Double.NaN;
        settled = false;
    }

    /**
     * Use when no velocity source is available. The turn rate is estimated from turnAngle, which
     * is noisier and later than odometry velocity, so tracking lags a little more.
     */
    public double update(double turnAngleDeg, int rawTicks) {
        double now = System.nanoTime() * 1e-9;
        double dt = now - lastTime;
        if (!(dt > 0 && dt < MAX_DT_SEC)) {
            estimatedRate = 0;
        } else {
            double rate = wrap180(turnAngleDeg - lastTurnAngle) / dt; // no spike at the +/-180 seam
            estimatedRate += dt / (RATE_FILTER_SEC + dt) * (rate - estimatedRate);
        }
        lastTurnAngle = turnAngleDeg;
        return update(turnAngleDeg, estimatedRate, rawTicks, now);
    }

    /** turnRateDegPerSec: how fast turnAngle is changing. See {@link #turnRateDegPerSec}. */
    public double update(double turnAngleDeg, double turnRateDegPerSec, int rawTicks) {
        return update(turnAngleDeg, turnRateDegPerSec, rawTicks, System.nanoTime() * 1e-9);
    }

    /** Returns power for BOTH servos. Send it with TurretConfig.setServos(). */
    double update(double turnAngleDeg, double turnRateDegPerSec, int rawTicks, double nowSec) {
        double pos = TurretConfig.ENCODER_SIGN * rawTicks;
        double dt = nowSec - lastTime;
        boolean restart = !(dt > 0 && dt < MAX_DT_SEC); // also true on the first call (NaN)
        lastTime = nowSec;

        targetDeg = chooseTarget(turnAngleDeg, pos / TPD);
        errorTicks = targetDeg * TPD - pos;
        double velRef = reachable ? turnRateDegPerSec * TPD : 0; // parked at a limit: do not push

        if (restart) {
            vel = 0;
            integral = 0;
            stallBoost = 0;
            accelRef = 0;
            settled = false;
        } else {
            vel += dt / (VEL_FILTER_SEC + dt) * ((pos - lastPos) / dt - vel);
            accelRef += dt / (ACCEL_FILTER_SEC + dt) * ((velRef - lastVelRef) / dt - accelRef);
        }
        lastPos = pos;
        lastVelRef = velRef;

        // Hysteresis: stop inside ENTER, stay stopped until EXIT. This is what prevents hunting.
        boolean moving = Math.abs(velRef) > MOVING_DEG_PER_SEC * TPD;
        double absError = Math.abs(errorTicks);
        if (moving || absError > SETTLE_EXIT_DEG * TPD) {
            settled = false;
        } else if (absError < SETTLE_ENTER_DEG * TPD
                && Math.abs(vel) < SETTLE_SPEED_DEG_PER_SEC * TPD) {
            settled = true;
        }
        if (settled) {
            integral = 0;
            stallBoost = 0;
            return 0;
        }

        // KV + KD on the target speed: KV holds the speed, KD cancels the drag that derivative on
        // measurement would otherwise put on a moving target.
        double drive = KP * errorTicks + integral + (KV + KD) * velRef + KA * accelRef;
        double track = KS_TRACK * Range.clip(velRef / (KS_TRACK_FULL_DEG_PER_SEC * TPD), -1, 1);
        // Deadband compensation in the direction we want to go, faded in over the ENTER band.
        // Breaking loose takes more power than keeping moving, so use the larger value at rest.
        boolean still = Math.abs(vel) < MOVING_DEG_PER_SEC * TPD;
        // Stuck off target: keep adding power until it breaks loose, then drop the extra at once.
        double far = Range.clip((absError / TPD - FAR_START_DEG) / (FAR_FULL_DEG - FAR_START_DEG), 0, 1);
        double stallRate = STALL_RATE + far * Math.max(0, STALL_RATE_FAR - STALL_RATE);
        stallBoost = still && !restart ? Math.min(stallBoost + stallRate * dt, I_MAX) : 0;
        double ks = (still ? KS_STATIC : KS + far * KS_FAR) + stallBoost;
        double fade = KP * SETTLE_ENTER_DEG * TPD;
        double friction = fade > 0 ? ks * Range.clip(drive / fade, -1, 1) : 0;
        double raw = drive + friction + track - KD * vel;
        double fast = Math.max((absError / TPD - FAST_START_DEG) / (FAST_FULL_DEG - FAST_START_DEG),
                Math.abs(velRef) / (FAST_FULL_RATE_DEG_PER_SEC * TPD));
        double limit = OUTPUT_LIMIT + Range.clip(fast, 0, 1) * Math.max(0, FAST_LIMIT - OUTPUT_LIMIT);
        double power = Range.clip(raw, -limit, limit);

        // Anti-windup: integrate only close to the target and only while not saturated.
        if (!restart && absError < I_ZONE_DEG * TPD) {
            if (raw == power) integral = Range.clip(integral + KI * errorTicks * dt, -I_MAX, I_MAX);
        } else {
            integral = 0;
        }

        if (!TurretConfig.CONTINUOUS_ROTATION) {
            if (pos >= TurretConfig.MAX_TICKS && power > 0) return 0;
            if (pos <= TurretConfig.MIN_TICKS && power < 0) return 0;
        }
        return power;
    }

    /**
     * turnAngle, turnAngle+360 and turnAngle-360 all aim at the same spot. Pick one inside the
     * travel limits, preferring the one we are already going to. If none fits, park at the limit
     * that is closest in angle.
     */
    private double chooseTarget(double turnAngleDeg, double posDeg) {
        if (TurretConfig.CONTINUOUS_ROTATION) {
            reachable = true;
            return posDeg + wrap180(turnAngleDeg - posDeg);
        }
        // Target just past the end we are at: wait there, so it cannot swing back and forth.
        if (!Double.isNaN(targetDeg)) {
            double next = targetDeg + wrap180(turnAngleDeg - targetDeg);
            double end = Range.clip(next, TurretConfig.MIN_DEG, TurretConfig.MAX_DEG);
            if (next != end && Math.abs(next - end) <= SEAM_WAIT_DEG) {
                reachable = false;
                return end;
            }
        }
        double best = Double.NaN, bestCost = Double.MAX_VALUE;
        for (int k = -2; k <= 2; k++) {
            double candidate = turnAngleDeg + 360.0 * k;
            if (candidate < TurretConfig.MIN_DEG || candidate > TurretConfig.MAX_DEG) continue;
            double cost = Math.abs(candidate - posDeg);
            if (Math.abs(candidate - targetDeg) < 180.0) cost -= WRAP_HYSTERESIS_DEG;
            if (cost < bestCost) {
                bestCost = cost;
                best = candidate;
            }
        }
        reachable = !Double.isNaN(best);
        if (reachable) return best;
        double toMax = Math.abs(wrap180(turnAngleDeg - TurretConfig.MAX_DEG));
        double toMin = Math.abs(wrap180(turnAngleDeg - TurretConfig.MIN_DEG));
        if (Math.abs(toMax - toMin) < WRAP_HYSTERESIS_DEG && !Double.isNaN(targetDeg)) {
            // Nearly a tie: stay on the side we are on instead of swinging back and forth.
            return targetDeg > (TurretConfig.MIN_DEG + TurretConfig.MAX_DEG) / 2
                    ? TurretConfig.MAX_DEG : TurretConfig.MIN_DEG;
        }
        return toMax < toMin ? TurretConfig.MAX_DEG : TurretConfig.MIN_DEG;
    }

    /**
     * Rate of change of turnAngle in deg/s.
     * dx = hiveX - x, dy = hiveY - y. vx, vy = FIELD-frame robot velocity in the same length unit
     * per second. omega = robot turn rate in rad/s, CCW positive.
     */
    public static double turnRateDegPerSec(double dx, double dy, double vx, double vy, double omega) {
        double r2 = Math.max(dx * dx + dy * dy, 1e-6);
        return Math.toDegrees((dy * vx - dx * vy) / r2 - omega);
    }

    /** True when aimed within tolerance at a target the turret can actually reach. */
    public boolean atTarget() { return reachable && Math.abs(errorTicks) <= SETTLE_EXIT_DEG * TPD; }
    /** False when the target is outside the travel limits. Turn the robot. */
    public boolean isReachable() { return reachable; }
    public double getErrorDeg() { return errorTicks / TPD; }
    public double getTargetDeg() { return targetDeg; }

    private static double wrap180(double deg) {
        return deg - 360.0 * Math.floor((deg + 180.0) / 360.0);
    }
}
