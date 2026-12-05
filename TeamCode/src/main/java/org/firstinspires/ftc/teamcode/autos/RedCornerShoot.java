package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * ╔══════════════════════════════════════════════════════════════════════════════════════════════╗
 * ║  RED CORNER SHOOT — shoot from the corner (turret left), then drive to park                  ║
 * ║  ➜ Just edit the poses below. BLUE uses these same poses, rotated 180° automatically.        ║
 * ║    The routine and its settings are in CornerShootBase.                                      ║
 * ╚══════════════════════════════════════════════════════════════════════════════════════════════╝
 *
 *  p.of(x, y, heading)   inches, heading in degrees, Pedro coordinates (from the visualizer)
 */
@Autonomous(name = "Red Corner Shoot", group = "Red")
public class RedCornerShoot extends CornerShootBase {

    private static final PoseFactory p = PoseFactory.degrees();

    //==[POSES — RED SIDE, FROM THE PEDRO VISUALIZER]===============================================

    static final Pose START_POSE = p.of(8.4244, 10.1811, 0);       // robot placed facing 0° (toward x = 144)
    static final Pose DRIVE_OUT  = p.of(20.9658, 14.1889, 0);      // end of path 1 (holds 0°)
    static final Pose DRIVE_UP   = p.of(21.2463, 106.0963, 90);    // end of path 2 (holds 90°)
    static final Pose PARK_POSE  = p.of(15.824, 106.2155, 90);     // end of path 3 (holds 90°)


    public RedCornerShoot() {
        super(false, START_POSE, DRIVE_OUT, DRIVE_UP, PARK_POSE);
    }
}
