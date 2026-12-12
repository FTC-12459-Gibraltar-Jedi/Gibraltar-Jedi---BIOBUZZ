package org.firstinspires.ftc.teamcode.autos;

import com.acmerobotics.dashboard.config.Config;

/*
 * ╔══════════════════════════════════════════════════════════════════════════════════════════════╗
 * ║  AUTO SHOTS — how to aim from each auto START SPOT (red and blue use the same numbers)      ║
 * ╚══════════════════════════════════════════════════════════════════════════════════════════════╝
 *
 *  Every auto that starts on the same spot shoots the same way, so tune a spot ONCE here.
 *  Live-editable in FTC Dashboard → "Auto Shots". Copy good values back into this file.
 *
 *   • PRESET_ROW   which TeleOp preset to shoot with (ShooterConstants.PRESETS) —
 *                  turret angle + hood + RPM, exactly the same as pressing that button:
 *                  0 = dpad DOWN (turret 0)   1 = RIGHT BUMPER (turret -44, right)   2 = dpad UP (turret 0)   3 = LEFT BUMPER (turret +44, left)
 *  To change an auto's shot, tune the preset itself in ShooterConstants (TeleOp uses it too).
 */
@Config("Auto Shots")
public class AutoShots {

    // FAR corner — start (8, 10) facing 0°. Turret turns LEFT: LEFT BUMPER preset.
    public static int FAR_PRESET_ROW = 3;

    // CLOSE corner — start (8, 133.5) facing 0°. Turret turns RIGHT: RIGHT BUMPER preset.
    public static int CLOSE_PRESET_ROW = 1;

    // STRAIGHT — start (57.5, 8) facing 90° (up the field). Turret forward: dpad UP preset.
    public static int STRAIGHT_PRESET_ROW = 2;

    // shooting (all autos):
    //   aim + spin up → at speed → SETTLE → open stop → FIRE → UNJAM (reverse) → CLEAR (forward) → close stop
    public static double SPIN_UP_TIMEOUT_MS = 3000;   // max wait for the flywheel before shooting anyway
    public static double SETTLE_SEC = 0.5;            // extra wait once at speed so the RPM levels off
    public static double FIRE_SEC = 1.5;              // how long the transfer + intake feed balls (then the reverse)
    public static double UNJAM_SEC = 1.0;             // then transfer REVERSE (intake off) to free a stuck ball
    public static double CLEAR_SEC = 1.0;             // then forward again to launch it

    // 8 BALL TIP (Straight start): shoot, intake into the corner, shoot again from the corner, park
    public static double TIP_FIRST_TURRET_DEG = -90;  // first shot: turret 90° RIGHT (hood + RPM from STRAIGHT_PRESET_ROW)
    public static double TIP_BACKOUT_SEC = 0.5;       // after the first shot: stop OPEN + transfer REVERSE so no ball jams at the stop
    public static double TIP_CORNER_SPEED = 0.35;     // drive into the corner at this fraction of full speed
    public static double TIP_CORNER_MAX_SEC = 4.0;    // if the wall blocks it before the point, stop pushing after this long and go on
    public static double TIP_CORNER_WAIT_SEC = 3.5;   // sit in the corner collecting balls
    public static double TIP_CORNER_FIRE_SEC = 2.5;   // corner shot fires longer (more balls), then UNJAM + CLEAR as usual
                                                      // (TIP_BACKOUT_SEC + TIP_CORNER_FIRE_SEC are used by the Flower auto too)

    // 8 BALL FLOWER (Straight start on the scoring-side wall): shoot, intake from the flower, corner shot, park left
    public static double FLOWER_RAMP_MOVE_SEC = 0.5;  // after turning to face the flower: wait for the ramp to fold down, then drive in
    public static double FLOWER_IN_SPEED = 0.2;       // drive INTO the flower at this fraction of full speed (very slow)
    public static double FLOWER_IN_MAX_SEC = 2.0;     // if the flower blocks it before the point, stop pushing after this long and go on
    public static double FLOWER_SIT_SEC = 3.0;        // sit in the flower collecting
    public static double FLOWER_WIGGLE_DEG = 5;       // while sitting: turn this far left / right of straight (0 = sit still)
    public static double FLOWER_WIGGLE_SEC = 0.4;     // time for each swing
    public static double FLOWER_BACK_SPEED = 0.3;     // back out of the flower slowly
                                                      // corner shot = RIGHT BUMPER preset (CLOSE_PRESET_ROW)
                                                      // corner shot = gamepad 2 dpad RIGHT (back side of RIGHT BUMPER)

    // timing variants (seconds from the START of auto — auto is 30 s long)
    // Close: shooting takes ~5 s after this, plus the short park — 18 leaves time to be parked by 30 s
    public static double WAIT_TO_SHOOT_AT_SEC = 18;   // "Wait + Shoot" autos: shoot at this time
    public static double WAIT_TO_MOVE_AT_SEC = 20;    // "Wait to Move" autos: start driving at this time

    // driving to park: ROUND each corner into a curve this many inches before/after the point, so
    // the whole park is ONE smooth drive with no stops (only stops at the end).
    // 0 = old behavior: stop at every point (and turn in place first if TURN_BEFORE_LEG).
    // Bigger = smoother/faster but cuts the corner more. Auto-shrinks on short legs.
    public static double CORNER_ROUND_IN = 8;

    // only used when CORNER_ROUND_IN = 0: turn in place to each leg's heading BEFORE driving it
    public static boolean TURN_BEFORE_LEG = true;
    public static double TURN_TOLERANCE_DEG = 3;      // turn counts as done within this many degrees
    public static double TURN_TIMEOUT_MS = 1500;      // drive on anyway after this long
}
