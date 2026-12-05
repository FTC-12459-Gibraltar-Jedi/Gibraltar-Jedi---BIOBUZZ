package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/*
 * ╔══════════════════════════════════════════════════════════════════════════════════════════════╗
 * ║  ALLIANCE LIGHT                                                                              ║
 * ║  goBILDA RGB Indicator Light — blue on blue alliance, red on red alliance.                   ║
 * ╚══════════════════════════════════════════════════════════════════════════════════════════════╝
 *
 *  Robot configuration: add it as a SERVO named "RGB light" (it's PWM controlled — the servo
 *  position picks the color). If it isn't configured, this does nothing instead of crashing.
 *
 *  goBILDA color positions:  0 = off   0.279 = red   0.333 = orange   0.388 = yellow
 *                            0.500 = green   0.555 = azure   0.611 = blue   0.722 = violet   1.0 = white
 */
@Config("Alliance Light")
public class AllianceLight {

    public static double RED = 0.279;
    public static double BLUE = 0.611;
    public static double OFF = 0.0;

    private final Servo light;    // "RGB light" (null if not configured)

    public AllianceLight(HardwareMap hardwareMap) {
        light = hardwareMap.tryGet(Servo.class, "RGB light");
    }

    public void show(boolean blueAlliance) {
        if (light != null) light.setPosition(blueAlliance ? BLUE : RED);
    }

    public void off() {
        if (light != null) light.setPosition(OFF);
    }

    public boolean isConnected() { return light != null; }
}
