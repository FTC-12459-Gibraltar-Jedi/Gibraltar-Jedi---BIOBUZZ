package org.firstinspires.ftc.teamcode.autos.red;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.autos.AutoPaths;
import org.firstinspires.ftc.teamcode.autos.ShootParkAuto;
import org.firstinspires.ftc.teamcode.pedro.FieldConstants;

// RED Far - 3 Ball + Wait + Park Right. Path: AutoPaths.FAR_PARK_RIGHT (red side).
// Aim + times: AutoShots. Hide it from the Driver Station: put @Disabled above @Autonomous.
@Autonomous(name = "Red - Far - 3 Ball + Wait + Park Right", group = "Red")
public class RedFarShootWaitParkRight extends ShootParkAuto {
    public RedFarShootWaitParkRight() {
        super("RED - FAR - 3 BALL + WAIT + PARK RIGHT", false, Spot.FAR, Timing.WAIT_TO_MOVE,
                FieldConstants.RED_FAR_START, AutoPaths.FAR_PARK_RIGHT);
    }
}
