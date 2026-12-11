package org.firstinspires.ftc.teamcode.autos.red;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.autos.AutoPaths;
import org.firstinspires.ftc.teamcode.autos.ShootParkAuto;
import org.firstinspires.ftc.teamcode.pedro.FieldConstants;

// RED Straight - 3 Ball + Park Right. Path: AutoPaths.STRAIGHT_PARK_RIGHT (red side).
// Aim + times: AutoShots. Hide it from the Driver Station: put @Disabled above @Autonomous.
@Autonomous(name = "Red - Straight - 3 Ball + Park Right", group = "Red")
public class RedStraightShootParkRight extends ShootParkAuto {
    public RedStraightShootParkRight() {
        super("RED - STRAIGHT - 3 BALL + PARK RIGHT", false, Spot.STRAIGHT, Timing.NOW,
                FieldConstants.RED_STRAIGHT_START, AutoPaths.STRAIGHT_PARK_RIGHT);
    }
}
