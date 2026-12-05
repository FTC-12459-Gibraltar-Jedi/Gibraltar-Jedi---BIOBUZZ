package org.firstinspires.ftc.teamcode.autos.blue;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.autos.AutoPaths;
import org.firstinspires.ftc.teamcode.autos.ShootParkAuto;
import org.firstinspires.ftc.teamcode.pedro.FieldConstants;

// BLUE Straight - Shoot + Park Right. Path: AutoPaths.STRAIGHT_PARK_RIGHT (red side), rotated 180° for blue.
// Aim + times: AutoShots. Hide it from the Driver Station: put @Disabled above @Autonomous.
@Autonomous(name = "Blue - Straight - Shoot + Park Right", group = "Blue")
public class BlueStraightShootParkRight extends ShootParkAuto {
    public BlueStraightShootParkRight() {
        super("BLUE - STRAIGHT - SHOOT + PARK RIGHT", true, Spot.STRAIGHT, Timing.NOW,
                FieldConstants.RED_STRAIGHT_START, AutoPaths.STRAIGHT_PARK_RIGHT);
    }
}
