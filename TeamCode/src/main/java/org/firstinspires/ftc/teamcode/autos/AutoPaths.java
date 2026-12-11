package org.firstinspires.ftc.teamcode.autos;

import static org.firstinspires.ftc.teamcode.autos.ShootParkAuto.constant;
import static org.firstinspires.ftc.teamcode.autos.ShootParkAuto.linear;
import static org.firstinspires.ftc.teamcode.autos.ShootParkAuto.reverse;
import static org.firstinspires.ftc.teamcode.autos.ShootParkAuto.tangent;

/*
 * ╔══════════════════════════════════════════════════════════════════════════════════════════════╗
 * ║  AUTO PATHS — every auto's drive, RED side, copied from the visualizer .pp.json files        ║
 * ║  ➜ Edit a path HERE and both the red and blue version of that auto change.                   ║
 * ╚══════════════════════════════════════════════════════════════════════════════════════════════╝
 *
 *  Each leg is where it ENDS (it starts where the last one ended):
 *    linear(x, y, startDeg, endDeg)  heading turns from start to end    (visualizer "linear")
 *    tangent(x, y)                   faces the way it drives            (visualizer "tangential")
 *    reverse(x, y)                   drives BACKWARDS along the line    (visualizer "tangential" + reverse)
 *    constant(x, y, deg)             holds one heading
 *
 *  Start spots and parks are in FieldConstants:
 *    Far start (8, 10, 0°)   Close start (8, 133.5, 0°)   Straight start (57.5, 8, 90°)
 *    Right park (12, 94)     Left park (12, 120)
 */
public final class AutoPaths {

    private AutoPaths() {}

    // "Far Shoot and Park Left.pp.json"
    public static final ShootParkAuto.Leg[] FAR_PARK_LEFT = {
            linear(25, 25, 0, 0),       // out of the corner
            tangent(25, 120),           // up the field
            reverse(12, 120),           // back into the LEFT park (ends facing 0°)
    };

    // "Far Shoot and Park Right.pp.json"
    public static final ShootParkAuto.Leg[] FAR_PARK_RIGHT = {
            linear(25, 25, 0, 0),       // out of the corner
            tangent(25, 94),            // up the field
            reverse(12, 94),            // back into the RIGHT park (ends facing 0°)
    };

    // "Close Shoot and Park Left.pp.json"
    public static final ShootParkAuto.Leg[] CLOSE_PARK_LEFT = {
            linear(12, 120, 0, 0),      // short hop into the LEFT park
    };

    // "Straight Shoot and Park Right.pp.json"
    public static final ShootParkAuto.Leg[] STRAIGHT_PARK_RIGHT = {
            linear(57.5, 25, 90, 90),   // off the audience wall
            tangent(30, 25),            // over toward our wall
            tangent(30, 94),            // up the field
            reverse(12, 94),            // back into the RIGHT park, same spot as Far Park Right (ends facing 0°)
    };

    // STRAIGHT 8 BALL TIP — start (56, 8) facing 180° (toward the corner). From "Straight 8 Ball Tip.pp.json".
    public static final ShootParkAuto.Leg TIP_INTO_CORNER =
            linear(7, 8, 180, 180);     // into the corner, intake first (driven slow, intake on)
    public static final ShootParkAuto.Leg[] TIP_PARK_RIGHT = {
            constant(25, 25, 180),      // back out of the corner
            tangent(25, 94),            // up the field
            reverse(12, 94),            // back into the RIGHT park (same spot as the others)
    };

    // STRAIGHT 8 BALL FLOWER — start (58.5, 133.5) facing 270° (down the field). From "Straight 8 ball tip flower.pp.json".
    public static final ShootParkAuto.Leg[] FLOWER_PARK_LEFT = {
            linear(58.5, 119, 270, 270),   // forward off the wall
            tangent(46.5, 119),            // over, in front of the flower
            tangent(46.5, 126.5),          // INTO the flower (ramp down, intake on, very slow)
            reverse(46.5, 119),            // back out (slow), then ramp up
            constant(8, 133.5, 0),         // into the corner — shoot (RIGHT BUMPER preset)
            constant(12, 120, 0),          // LEFT park (same spot as Close)
    };
}
