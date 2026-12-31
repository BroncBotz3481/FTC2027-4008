package org.firstinspires.ftc.teamcode.TeleOp.Method2;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.Range;

/**
 * Single source of truth for turret geometry, signs and limits.
 * SysID, the step test and match code all use this file, so gains are always
 * measured and used with the same signs, trims and units.
 *
 * SIGN RULE (check in this order):
 *   1. Turn the turret COUNTER-CLOCKWISE seen from above. Position must go UP.
 *      If not, flip ENCODER_SIGN. (atan2 and heading are CCW-positive.)
 *   2. Positive power must make position go UP. TurretSysIdOpMode tests this for
 *      each servo separately and tells you which SERVOx_REVERSED flag to flip.
 */
public final class TurretConfig {
    private TurretConfig() {}

    // ---- Gearing ---------------------------------------------------------------------------
    // Servo 56T -> 14T on the encoder shaft. Same shaft: 60T -> 120T turret gear.
    /** Encoder-shaft revolutions per turret revolution (the 2:1 stage). */
    public static final double SHAFT_REVS_PER_TURRET_REV = 120.0 / 60.0;
    /** Servo revolutions per turret revolution = 0.5: the turret turns twice per servo turn. */
    public static final double GEAR_RATIO = SHAFT_REVS_PER_TURRET_REV * 14.0 / 56.0;

    // ---- Encoder --------------------------------------------------------------------------
    // TODO(team): 8192 is the REV Through Bore Encoder. Change it if yours is different.
    public static final double ENCODER_COUNTS_PER_REV = 8192.0;
    /** The encoder is on the 14T/60T shaft. */
    public static final double ENCODER_REVS_PER_TURRET_REV = SHAFT_REVS_PER_TURRET_REV;
    public static final double TICKS_PER_DEGREE =
            ENCODER_COUNTS_PER_REV * ENCODER_REVS_PER_TURRET_REV / 360.0;
    /** +1 or -1. Applied on top of intakeMain2's REVERSE direction, which already flips the count. */
    public static final double ENCODER_SIGN = 1.0;

    // ---- Drive ----------------------------------------------------------------------------
    /** goBILDA 25-2 Torque servo, no load, 6.0 V. */
    public static final double SERVO_NO_LOAD_RPM = 50.0;
    public static final double THEORETICAL_MAX_DEG_PER_SEC = SERVO_NO_LOAD_RPM * 6.0 / GEAR_RATIO;

    // ---- Travel, measured from wherever the turret was when HwMap.Map() reset the encoder ----
    // +/-180 covers the full 360 degrees. At the end of travel the turret swings around the other way.
    public static final double MIN_DEG = -180.0;
    public static final double MAX_DEG = 180.0;
    /** true ONLY if nothing (cables, stops) limits rotation. Then it always takes the short way. */
    public static final boolean CONTINUOUS_ROTATION = false;
    public static final double MIN_TICKS = MIN_DEG * TICKS_PER_DEGREE;
    public static final double MAX_TICKS = MAX_DEG * TICKS_PER_DEGREE;

    // ---- Servos ---------------------------------------------------------------------------
    /** Both true matches the current HwMap. */
    public static final boolean SERVO1_REVERSED = true;
    public static final boolean SERVO2_REVERSED = true;
    /** Power that makes each servo truly stop. Measured by SysID. */
    public static final double SERVO1_TRIM = 0.015;
    public static final double SERVO2_TRIM = 0.015;

    /** Call once after HwMap.Map(). */
    public static void configureServos(CRServo servo1, CRServo servo2) {
        servo1.setDirection(SERVO1_REVERSED ? CRServo.Direction.REVERSE : CRServo.Direction.FORWARD);
        servo2.setDirection(SERVO2_REVERSED ? CRServo.Direction.REVERSE : CRServo.Direction.FORWARD);
    }

    /** The only place turret servo power is written. A command of 0 sends the trimmed neutral. */
    public static void setServos(CRServo servo1, CRServo servo2, double cmd1, double cmd2) {
        servo1.setPower(Range.clip(cmd1 + SERVO1_TRIM, -1.0, 1.0));
        servo2.setPower(Range.clip(cmd2 + SERVO2_TRIM, -1.0, 1.0));
    }
}
