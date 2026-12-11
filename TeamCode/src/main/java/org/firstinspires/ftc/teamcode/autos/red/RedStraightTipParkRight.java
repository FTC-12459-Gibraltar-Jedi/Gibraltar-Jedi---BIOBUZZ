package org.firstinspires.ftc.teamcode.autos.red;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.autos.AutoPaths;
import org.firstinspires.ftc.teamcode.autos.ShootParkAuto;
import org.firstinspires.ftc.teamcode.pedro.FieldConstants;

// RED Straight - 8 Ball Tip + Park Right: shoot (turret 90° right), intake into the corner, shoot
// again from the corner (dpad RIGHT angle), then park right.
// Paths: AutoPaths.TIP_INTO_CORNER + TIP_PARK_RIGHT (red side). Numbers: AutoShots → TIP_...
// Hide it from the Driver Station: put @Disabled above @Autonomous.
@Autonomous(name = "Red - Straight - 8 Ball Tip + Park Right", group = "Red")
public class RedStraightTipParkRight extends ShootParkAuto {
    public RedStraightTipParkRight() {
        super("RED - STRAIGHT - 8 BALL TIP + PARK RIGHT", false, FieldConstants.RED_TIP_START,
                AutoPaths.TIP_INTO_CORNER, AutoPaths.TIP_PARK_RIGHT);
    }
}
