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
 *   • TURRET_DEG   turret angle for the shot, relative to the robot (0 = forward, + = left)
 *   • PRESET_ROW   hood + RPM from a TeleOp dpad preset (ShooterConstants.PRESETS):
 *                  0 = DOWN   1 = LEFT   2 = UP   3 = RIGHT   (the preset's turret angle is ignored)
 *
 *  ⚠ FAR uses the tested Corner Shoot numbers and STRAIGHT is the dpad UP preset. CLOSE is a
 *    first guess worked out from the field drawing — test it and adjust.
 */
@Config("Auto Shots")
public class AutoShots {

    // FAR corner — start (8, 10) facing 0°. Turret turns LEFT. Tested in Corner Shoot.
    public static double FAR_TURRET_DEG = 40;
    public static int FAR_PRESET_ROW = 3;

    // CLOSE corner — start (8, 133.5) facing 0°. Turret turns RIGHT.
    // ⚠ GUESS: about 65° right (~92" from the hive's audience-side cell) with the UP preset.
    public static double CLOSE_TURRET_DEG = -65;
    public static int CLOSE_PRESET_ROW = 2;

    // STRAIGHT — start (57.5, 8) facing 90° (up the field). Turret straight forward, dpad UP preset.
    public static double STRAIGHT_TURRET_DEG = 0;
    public static int STRAIGHT_PRESET_ROW = 2;

    // shooting (all autos):
    //   aim + spin up → at speed → SETTLE → open stop → FIRE → UNJAM (reverse) → CLEAR (forward) → close stop
    public static double SPIN_UP_TIMEOUT_MS = 3000;   // max wait for the flywheel before shooting anyway
    public static double SETTLE_SEC = 1.0;            // extra wait once at speed so the RPM levels off
    public static double FIRE_SEC = 5.0;              // how long the transfer + intake feed balls
    public static double UNJAM_SEC = 1.0;             // then transfer REVERSE (intake off) to free a stuck ball
    public static double CLEAR_SEC = 1.0;             // then forward again to launch it

    // timing variants (seconds from the START of auto — auto is 30 s long)
    // Close: shooting takes ~8 s after this, plus the short park — 18 leaves time to be parked by 30 s
    public static double WAIT_TO_SHOOT_AT_SEC = 18;   // "Wait + Shoot" autos: shoot at this time
    public static double WAIT_TO_MOVE_AT_SEC = 20;    // "Wait to Move" autos: start driving at this time
}
