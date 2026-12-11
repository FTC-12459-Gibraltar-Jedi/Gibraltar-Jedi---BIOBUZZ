package org.firstinspires.ftc.teamcode.autos.red;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.autos.AutoPaths;
import org.firstinspires.ftc.teamcode.autos.ShootParkAuto;
import org.firstinspires.ftc.teamcode.pedro.FieldConstants;

// RED Close - Wait + 3 Ball + Park Left. Path: AutoPaths.CLOSE_PARK_LEFT (red side).
// Aim + times: AutoShots. Hide it from the Driver Station: put @Disabled above @Autonomous.
@Autonomous(name = "Red - Close - Wait + 3 Ball + Park Left", group = "Red")
public class RedCloseWaitShootParkLeft extends ShootParkAuto {
    public RedCloseWaitShootParkLeft() {
        super("RED - CLOSE - WAIT + 3 BALL + PARK LEFT", false, Spot.CLOSE, Timing.WAIT_TO_SHOOT,
                FieldConstants.RED_CLOSE_START, AutoPaths.CLOSE_PARK_LEFT);
    }
}
