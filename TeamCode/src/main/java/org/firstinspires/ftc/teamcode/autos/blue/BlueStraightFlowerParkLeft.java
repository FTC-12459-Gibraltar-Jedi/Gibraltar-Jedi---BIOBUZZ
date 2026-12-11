package org.firstinspires.ftc.teamcode.autos.blue;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.autos.AutoPaths;
import org.firstinspires.ftc.teamcode.autos.ShootParkAuto;
import org.firstinspires.ftc.teamcode.pedro.FieldConstants;

// BLUE Straight - 8 Ball Flower + Park Left: shoot (dpad UP preset), drive to the flower, ramp down,
// creep in with the intake on, back out, ramp up, shoot from the corner (RIGHT BUMPER preset), park left.
// Path: AutoPaths.FLOWER_PARK_LEFT (red side). Numbers: AutoShots → FLOWER_...
// Hide it from the Driver Station: put @Disabled above @Autonomous.
@Autonomous(name = "Blue - Straight - 8 Ball Flower + Park Left", group = "Blue")
public class BlueStraightFlowerParkLeft extends ShootParkAuto {
    public BlueStraightFlowerParkLeft() {
        super("BLUE - STRAIGHT - 8 BALL FLOWER + PARK LEFT", true, Mode.FLOWER,
                FieldConstants.RED_FLOWER_START, AutoPaths.FLOWER_PARK_LEFT);
    }
}
