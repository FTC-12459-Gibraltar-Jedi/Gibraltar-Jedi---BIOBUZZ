package org.firstinspires.ftc.teamcode.pedro;

import com.acmerobotics.dashboard.config.Config;

/*
 * ╔══════════════════════════════════════════════════════════════════════════════════════════════╗
 * ║  PATH BRAKING — fixes paths overshooting their end point                                     ║
 * ╚══════════════════════════════════════════════════════════════════════════════════════════════╝
 *
 *  Pedro 3 docs: https://pedropathing.com/docs/pathing/reference/pathconstraints
 *  Live-editable in FTC Dashboard → "Path Braking". Changes apply the next time an OpMode INITs.
 *  Copy good values back into this file. Try ONE at a time, in this order:
 *
 *  1. BRAKE_AGGRESSION  (Pedro default 1.0)  How much overshoot is allowed when it commits to
 *                       braking. Below 1 biases it to UNDERSHOOT (brakes earlier).
 *                       Still overshoots → lower it (0.55, 0.5). Stops short of the end → raise it.
 *
 *  2. MAX_PATH_SPEED    (Pedro default: no limit)  Path top speed as a FRACTION of the robot's
 *                       max speed: 0.75 = 75%. 0 here = no limit. Slower = less to stop.
 *
 *  3. MAX_BRAKING_POWER (Pedro default 0.2)  Cap on the reverse power used to brake. Too low
 *                       = can't stop in time. Docs warn: too high risks burning out the hub,
 *                       so go up in small steps (0.25, 0.3) and don't go far past that.
 */
@Config("Path Braking")
public class PathBraking {
    public static double BRAKE_AGGRESSION = 0.65;
    public static double MAX_PATH_SPEED = 0;          // fraction 0-1, 0 = no limit
    public static double MAX_BRAKING_POWER = 0.2;     // Pedro's default
}
