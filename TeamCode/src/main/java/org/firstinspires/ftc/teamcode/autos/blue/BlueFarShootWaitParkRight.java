package org.firstinspires.ftc.teamcode.autos.blue;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.autos.AutoPaths;
import org.firstinspires.ftc.teamcode.autos.ShootParkAuto;
import org.firstinspires.ftc.teamcode.pedro.FieldConstants;

// BLUE Far - 3 Ball + Wait + Park Right. Path: AutoPaths.FAR_PARK_RIGHT (red side), rotated 180° for blue.
// Aim + times: AutoShots. Hide it from the Driver Station: put @Disabled above @Autonomous.
@Autonomous(name = "Blue - Far - 3 Ball + Wait + Park Right", group = "Blue")
public class BlueFarShootWaitParkRight extends ShootParkAuto {
    public BlueFarShootWaitParkRight() {
        super("BLUE - FAR - 3 BALL + WAIT + PARK RIGHT", true, Spot.FAR, Timing.WAIT_TO_MOVE,
                FieldConstants.RED_FAR_START, AutoPaths.FAR_PARK_RIGHT);
    }
}
