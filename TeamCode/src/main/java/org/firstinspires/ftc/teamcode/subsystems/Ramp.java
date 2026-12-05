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
 *  Robot configuration: two SERVOS named "flower1" and "flower2".
 *  If either name isn't in the configuration, that servo is skipped instead of crashing
 *  (telemetry says "NOT CONFIGURED") — check the names on the robot.
 *
 *  Position 0 = ramp all the way UP (stowed). The ramp goes UP at INIT.
 *
 *  ⚠ SETTING IT UP (live on FTC Dashboard → "Ramp"):
 *   1. DOWN = 0.5 is a guess. Change it until the ramp sits flat on the floor.
 *   2. If the two servos fight each other (one goes down, one goes up), they're mounted
 *      mirrored: set FLOWER2_REVERSED = true.
 *   3. Copy the good values back into this file.
 */
@Config("Ramp")
public class Ramp {

    //==[SETTINGS]==================================================================================

    public static double UP = 0.0;                    // ramp all the way up (stowed)
    public static double DOWN = 0.5;                  // ⚠ GUESS — ramp folded down to the floor
    public static boolean FLOWER2_REVERSED = false;   // true if flower2 is mounted mirrored to flower1


    //==[HARDWARE]==================================================================================

    private final Servo flower1;   // "flower1" (null if not configured)
    private final Servo flower2;   // "flower2" (null if not configured)
    private boolean down = false;

    public Ramp(HardwareMap hardwareMap) {
        flower1 = hardwareMap.tryGet(Servo.class, "flower1");
        flower2 = hardwareMap.tryGet(Servo.class, "flower2");
        up();
    }


    //==[CONTROL]===================================================================================

    public void up()     { down = false; apply(); }
    public void down()   { down = true;  apply(); }
    public void toggle() { down = !down; apply(); }
    public boolean isDown() { return down; }

    // call every loop so Dashboard changes to UP / DOWN show up right away
    public void apply() {
        double pos = down ? DOWN : UP;
        if (flower1 != null) flower1.setPosition(pos);
        if (flower2 != null) flower2.setPosition(FLOWER2_REVERSED ? 1.0 - pos : pos);
    }

    public String status() {
        if (flower1 == null && flower2 == null) return "NOT CONFIGURED (\"flower1\", \"flower2\")";
        if (flower1 == null) return "\"flower1\" NOT CONFIGURED";
        if (flower2 == null) return "\"flower2\" NOT CONFIGURED";
        return down ? "DOWN" : "up";
    }


    //==[IVY COMMANDS — FOR AUTONOMOUS]=============================================================

    public Command downCommand() { return instant(this::down); }
    public Command upCommand()   { return instant(this::up); }
}
