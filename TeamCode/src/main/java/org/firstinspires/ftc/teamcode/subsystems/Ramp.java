package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/*
 * ╔══════════════════════════════════════════════════════════════════════════════════════════════╗
 * ║  FLOWER RAMP                                                                                 ║
 * ║  Two servos that fold a ramp down in front of the robot to get pollen out of the flowers.   ║
 * ╚══════════════════════════════════════════════════════════════════════════════════════════════╝
 *
 *  Robot configuration: two SERVOS named "flower left" and "flower right" (all lowercase).
 *  If either name isn't in the configuration, that servo is skipped instead of crashing
 *  (telemetry says "NOT CONFIGURED") — check the names on the robot.
 *
 *  Position 0 = ramp all the way UP (stowed). The ramp goes UP at INIT.
 *
 *  ⚠ SETTING IT UP (live on FTC Dashboard → "Ramp"):
 *   1. DOWN = 0.5 is a guess. Change it until the ramp sits flat on the floor.
 *   2. If the two servos fight each other (one goes down, one goes up), they're mounted
 *      mirrored: set FLOWER_RIGHT_REVERSED = true.
 *   3. Copy the good values back into this file.
 */
@Config("Ramp")
public class Ramp {

    //==[SETTINGS]==================================================================================

    public static double UP = 0.05;                    // ramp all the way up (stowed)
    public static double MID = 0.1;                   // partway down (gamepad 1 B)
    public static double DOWN = 0.45;                 // ramp folded down to the floor (gamepad 1 A)
    public static boolean FLOWER_RIGHT_REVERSED = true;    // right servo is mounted mirrored to the left, so it's inverted


    //==[HARDWARE]==================================================================================

    private final Servo flowerLeft;    // "flower left"  (null if not configured)
    private final Servo flowerRight;   // "flower right" (null if not configured)
    private enum Spot { UP, MID, DOWN }
    private Spot spot = Spot.UP;

    public Ramp(HardwareMap hardwareMap) {
        flowerLeft = hardwareMap.tryGet(Servo.class, "flower left");
        flowerRight = hardwareMap.tryGet(Servo.class, "flower right");
        up();
    }


    //==[CONTROL]===================================================================================

    public void up()     { spot = Spot.UP;   apply(); }
    public void mid()    { spot = Spot.MID;  apply(); }
    public void down()   { spot = Spot.DOWN; apply(); }

    // press once to go there, press the same button again to go back UP
    public void toggleDown() { if (spot == Spot.DOWN) up(); else down(); }
    public void toggleMid()  { if (spot == Spot.MID)  up(); else mid(); }

    public boolean isDown() { return spot == Spot.DOWN; }

    // call every loop so Dashboard changes to UP / MID / DOWN show up right away
    public void apply() {
        double pos = spot == Spot.DOWN ? DOWN : spot == Spot.MID ? MID : UP;
        if (flowerLeft != null) flowerLeft.setPosition(pos);
        if (flowerRight != null) flowerRight.setPosition(FLOWER_RIGHT_REVERSED ? 1.0 - pos : pos);
    }

    public String status() {
        if (flowerLeft == null && flowerRight == null) return "NOT CONFIGURED (\"flower left\", \"flower right\")";
        if (flowerLeft == null) return "\"flower left\" NOT CONFIGURED";
        if (flowerRight == null) return "\"flower right\" NOT CONFIGURED";
        return spot == Spot.DOWN ? "DOWN" : spot == Spot.MID ? "MID" : "up";
    }


    //==[IVY COMMANDS — FOR AUTONOMOUS]=============================================================

    public Command downCommand() { return instant(this::down); }
    public Command upCommand()   { return instant(this::up); }
}
