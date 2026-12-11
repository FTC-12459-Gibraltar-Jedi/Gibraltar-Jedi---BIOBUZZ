package org.firstinspires.ftc.teamcode.autos.blue;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.autos.AutoPaths;
import org.firstinspires.ftc.teamcode.autos.ShootParkAuto;
import org.firstinspires.ftc.teamcode.pedro.FieldConstants;

// BLUE Close - Wait + 3 Ball + Park Left. Path: AutoPaths.CLOSE_PARK_LEFT (red side), rotated 180° for blue.
// Aim + times: AutoShots. Hide it from the Driver Station: put @Disabled above @Autonomous.
@Autonomous(name = "Blue - Close - Wait + 3 Ball + Park Left", group = "Blue")
public class BlueCloseWaitShootParkLeft extends ShootParkAuto {
    public BlueCloseWaitShootParkLeft() {
        super("BLUE - CLOSE - WAIT + 3 BALL + PARK LEFT", true, Spot.CLOSE, Timing.WAIT_TO_SHOOT,
                FieldConstants.RED_CLOSE_START, AutoPaths.CLOSE_PARK_LEFT);
    }
}
