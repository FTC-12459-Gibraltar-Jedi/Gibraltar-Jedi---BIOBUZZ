package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

/*
 * ╔══════════════════════════════════════════════════════════════════════════════════════════════╗
 * ║  BALL SENSOR                                                                                 ║
 * ║  Digital sensor right before the shooter. Tells the transfer when a ball is staged.          ║
 * ╚══════════════════════════════════════════════════════════════════════════════════════════════╝
 *
 *  Robot configuration: EXPANSION HUB → Digital Devices → port 0 → "Digital Device",
 *  named "ballSensor".
 *
 *  If "Ball: YES" on telemetry is backwards (says YES with no ball), flip BALL_WHEN_LOW.
 *  If the sensor isn't configured, hasBall() is always false and the transfer won't auto-load.
 */
@Config("Ball Sensor")
public class BallSensor {

    // true = sensor pulls the line LOW when it sees a ball. Ours reads the other way (HIGH = ball).
    public static boolean BALL_WHEN_LOW = false;

    private final DigitalChannel sensor;    // "ballSensor" (null if not configured)

    public BallSensor(HardwareMap hardwareMap) {
        sensor = hardwareMap.tryGet(DigitalChannel.class, "ballSensor");
        if (sensor != null) sensor.setMode(DigitalChannel.Mode.INPUT);
    }

    public boolean hasBall() {
        if (sensor == null) return false;
        return sensor.getState() != BALL_WHEN_LOW;   // getState(): true = HIGH, false = LOW
    }

    public boolean isConnected() { return sensor != null; }
}
