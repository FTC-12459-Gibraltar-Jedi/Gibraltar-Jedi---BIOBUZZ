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
 *  1. BRAKE_AGGRESSION  (Pedro default 1.0)  Checked in Pedro 3.0.1's code: the distance left is
 *                       DIVIDED by this when deciding when to brake. So:
 *                         ABOVE 1 → thinks it's closer than it is → brakes EARLIER (less overshoot)
 *                         BELOW 1 → brakes LATER (more overshoot)
 *                       (The docs page words this backwards in one spot — trust this.)
 *                       Still overshoots → raise it (1.7, 2.0). Stops short / creeps in → lower it.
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
    public static double BRAKE_AGGRESSION = 1.5;      // >1 = brake earlier. ~8" overshoot ≈ 1.4-1.5
    public static double MAX_PATH_SPEED = 0.7;        // fraction 0-1, 0 = no limit
    public static double MAX_BRAKING_POWER = 0.2;     // Pedro's default (0.3 didn't help + hurt path tracking)

    // Copies the values above into Pedro's follower config. Pedro reads these live while following,
    // so calling this every INIT loop makes Dashboard / gamepad changes apply right away.
    public static void apply() {
        Constants.foresightConfig.brakeAggression.set(BRAKE_AGGRESSION);
        Constants.foresightConfig.maxPathSpeed.set(MAX_PATH_SPEED > 0     // fraction of max speed
                ? MAX_PATH_SPEED : com.pedropathing.algorithm.ForesightConfig.Constraint.NONE);
        Constants.foresightConfig.maxBrakingPower.set(MAX_BRAKING_POWER);
    }

    // What the follower is ACTUALLY using (read back from Pedro's config) — shown in INIT telemetry
    public static String status() {
        double speed = Constants.foresightConfig.maxPathSpeed.get();
        return String.format(java.util.Locale.US, "aggression %.2f   speed %s   braking power %.2f",
                Constants.foresightConfig.brakeAggression.get(),
                Double.isInfinite(speed) ? "no limit" : String.format(java.util.Locale.US, "%.0f%%", speed * 100),
                Constants.foresightConfig.maxBrakingPower.get());
    }
}
