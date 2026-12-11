package org.firstinspires.ftc.teamcode.pedro;

import com.acmerobotics.dashboard.config.Config;

/*
 * ╔══════════════════════════════════════════════════════════════════════════════════════════════╗
 * ║  SHOOTER CONSTANTS                                                                           ║
 * ║  Every number you tune for the flywheel, turret (yaw), and hood (pitch).                     ║
 * ║  Only numbers live here — the math that uses them is in subsystems/Shooter.java.             ║
 * ╚══════════════════════════════════════════════════════════════════════════════════════════════╝
 *
 *  LIVE TUNING:  @Config makes every non-final value below editable from FTC Dashboard
 *  (http://192.168.43.1:8080/dash → Configuration → "Shooter") while the robot runs.
 *  Changes made there are LOST when the robot restarts — copy good values back into this file.
 */
@Config("Shooter")
public class ShooterConstants {

    //==[PRESETS — GAMEPAD 2 DPAD DOWN/UP + BUMPERS]================================================
    // Each row:  { turret angle (degrees, 0 = forward, + = left),  hood pitch,  flywheel RPM }
    //  • dpad DOWN = row 0    RIGHT BUMPER = row 1    dpad UP = row 2    LEFT BUMPER = row 3
    //  • dpad LEFT / RIGHT reuse rows 3 / 1 with the turret swung to the back of the same side
    //    (180 - angle: 44° → 136°), same hood + RPM — nothing extra to tune for them.
    //  • To tune: load a preset, aim with the sticks until it scores, then HOLD Y + that
    //    button to save it until reboot. Copy the PRESET line from telemetry into here to keep it.
    //  • These values are what the robot uses (the saved-presets file is turned off in PresetStorage).

    public static double[][] PRESETS = {
            //  turret°   pitch   RPM
            {     0,      0.05,   2600 },   // row 0 — dpad DOWN     (close)
            {   -44,      0.35,   3550 },   // row 1 — RIGHT BUMPER  (turret right)   back side = dpad RIGHT
            {     0,      0.31,   3300 },   // row 2 — dpad UP       (far)
            {    44,      0.35,   3550 },   // row 3 — LEFT BUMPER   (turret left)    back side = dpad LEFT
    };


    //==[SHOT TABLE — AUTO AIM]=====================================================================
    // Used when gamepad 2 LEFT TRIGGER is held (auto aim). The turret aims itself; this table
    // sets hood + RPM from the distance to the goal.
    // Each row:  { distance to goal (inches),  hood pitch,  flywheel RPM }   sorted closest → furthest.
    // To tune a row: park, aim manually until it scores, copy the "SHOT_TABLE row" telemetry line here.

    public static double[][] SHOT_TABLE = {
            //  distance   pitch   RPM
            {    36.0,     0.05,   2600 },   // close
            {    72.0,     0.17,   3200 },   // middle
            {   120.0,     0.26,   3600 },   // far
    };


    //==[FLYWHEEL]==================================================================================

    public static boolean REVERSED = true;                // flip if the flywheel spins backwards
    public static final double TICKS_PER_REV = 28.0;      // encoder ticks per motor revolution

    public static double TARGET_RPM = 3100;               // starting speed, until a preset / auto aim changes it
    public static double RPM_TOLERANCE = 75;             // within this many RPM of target = "ready to shoot"

    // PIDF — gentle tuning that stops the flywheel from oscillating
    public static double kP = 0.00582;                    //prev:0.00482
    public static double kI = 0.00000;
    public static double kD = 0.00000;                    // keep at 0: the encoder is too noisy for D
    public static double kF = 0.000421;                   // raise if the flywheel can't reach high RPM prev:0.000421


    //==[TURRET YAW MOTOR]==========================================================================
    // goBILDA 312 RPM motor, 2.75 motor turns per 1 turret turn.
    // The encoder only counts from where it was zeroed: point the turret STRAIGHT FORWARD before
    // INIT, or press gamepad 2 X in TeleOp.

    public static final double TURRET_TICKS_PER_MOTOR_REV = 537.7;   // goBILDA 5203 312 RPM (was 384.5 for 435 RPM)
    public static final double TURRET_GEAR_RATIO = 2.75;             // motor turns per turret turn
    public static final double TURRET_TICKS_PER_DEG =
            TURRET_TICKS_PER_MOTOR_REV * TURRET_GEAR_RATIO / 360.0;  // ≈ 4.11

    // ⚠ Software limits so the turret can't twist its wires. 0° = straight forward, + = left.
    // Turns up to 150° each way; past that it waits, then swings around once the goal crosses
    // directly behind the robot (+ SNAP_HYSTERESIS).
    public static double TURRET_MIN_DEG = -150;
    public static double TURRET_MAX_DEG = 150;
    public static double TURRET_SNAP_HYSTERESIS_DEG = 10;   // stops it flipping back and forth right behind

    // Turret position PID (power per degree of error). Raise kP until it's snappy, kD if it wobbles.
    public static double TURRET_kP = 0.02;
    public static double TURRET_kD = 0.001;
    public static double TURRET_kS = 0.05;                  // minimum push when off target (beats motor friction)
    public static double TURRET_MAX_POWER = 0.6;
    // How fast turret power may change (power per second). 3.0 = 0 → 0.6 in 0.2 s. Lower = gentler
    // starts/stops (less gear / set-screw slip, slightly slower). 0 = no ramp (old behavior).
    // If it overshoots its target and swings back, raise this a little.
    public static double TURRET_RAMP_PER_SEC = 3.0;
    public static double TURRET_DEADBAND_DEG = 0.5;         // stop pushing when this close

    public static double YAW_DIRECTION = 1.0;             // flip to -1.0 if the turret aims the wrong way
    public static double YAW_OFFSET_DEG = 0.0;            // 180 if the shooter faces the back of the robot


    //==[HOOD PITCH SERVO]==========================================================================

    public static double PITCH_MIN = 0.02;                // hood at its lowest useful angle
    public static double PITCH_MAX = 0.35;                // hood at its highest useful angle

    // Gamepad 2 BACK parks the hood gear here so a replacement hood can be dropped in.
    // Allowed to be outside PITCH_MIN / PITCH_MAX.
    public static double HOOD_LOAD_POSITION = 0.47;
}
