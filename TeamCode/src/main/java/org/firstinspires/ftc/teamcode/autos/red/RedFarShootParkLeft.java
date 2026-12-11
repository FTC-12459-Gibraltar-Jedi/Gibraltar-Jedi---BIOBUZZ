package org.firstinspires.ftc.teamcode.autos.red;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.autos.AutoPaths;
import org.firstinspires.ftc.teamcode.autos.ShootParkAuto;
import org.firstinspires.ftc.teamcode.pedro.FieldConstants;

// RED Far - 3 Ball + Park Left. Path: AutoPaths.FAR_PARK_LEFT (red side).
// Aim + times: AutoShots. Hide it from the Driver Station: put @Disabled above @Autonomous.
@Autonomous(name = "Red - Far - 3 Ball + Park Left", group = "Red")
public class RedFarShootParkLeft extends ShootParkAuto {
    public RedFarShootParkLeft() {
        super("RED - FAR - 3 BALL + PARK LEFT", false, Spot.FAR, Timing.NOW,
                FieldConstants.RED_FAR_START, AutoPaths.FAR_PARK_LEFT);
    }
}
