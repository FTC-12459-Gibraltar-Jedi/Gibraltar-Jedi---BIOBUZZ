package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/*
 * ╔══════════════════════════════════════════════════════════════════════════════════════════════╗
 * ║  TRANSFER                                                                                    ║
 * ║  One motor that moves balls from the intake up into the shooter, plus the "stop" servo       ║
 * ║  that blocks balls from reaching the flywheel. The stop ONLY opens during a shot sequence.   ║
 * ║  Positive power = toward the shooter. Used by TeleOp AND autonomous.                         ║
 * ╚══════════════════════════════════════════════════════════════════════════════════════════════╝
 */
@Config("Transfer")
public class Transfer {

    //==[SETTINGS]==================================================================================

    public static final boolean REVERSED = false;   // flip if it pushes balls the wrong way
    public static double POWER = 1.0;               // power used to fire balls into the shooter
    public static double LOAD_POWER = 0.35;         // power while pulling balls up to the sensor
    public static double HOLD_POWER = 0.20;         // small REVERSE power holding a staged ball back (was 0.10)
                                                    // while the intake keeps pushing balls up behind it

    // Ball stop servo ("stop") — sits between the transfer and the flywheel
    public static double STOP_CLOSED = 0.0;         // blocks balls (set the servo horn to block at 0)
    public static double STOP_OPEN = 0.08;          // lets balls through (set on the robot)
    public static double STOP_OPEN_SEC = 0.15;      // time for the stop to swing open before feeding

    // Shot sequence (TeleOp gamepad 2 RT once the flywheel is at speed, and the autos):
    //   OPEN stop → FIRE forward → quick REVERSE → CLEAR forward again (gets the last ball out) → stop
    public static double FIRE_SEC = 2.0;            // 1. fire everything
    public static double UNJAM_REVERSE_SEC = 0.2;   // 2. quick reverse to free a stuck last ball
    public static double UNJAM_REVERSE_POWER = 1.0; //    power for that reverse
    public static double CLEAR_SEC = 0.5;           // 3. forward again to launch it
                                                    // (lower if balls overshoot past the sensor)


    //==[HARDWARE]==================================================================================

    private final DcMotor motor;    // "transfer"
    private final Servo stopServo;  // "stop"

    public Transfer(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, "transfer");
        motor.setDirection(REVERSED ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);   // stop balls dead when off
        stopServo = hardwareMap.get(Servo.class, "stop");
        closeStop();                                                    // closed from INIT on
    }


    //==[CONTROL]===================================================================================

    public void feed()       { motor.setPower(POWER); }        // firing
    public void load()       { motor.setPower(LOAD_POWER); }   // staging a ball at the sensor
    public void reverse()    { motor.setPower(-POWER); }       // manual: back balls out
    public void unjam()      { motor.setPower(-UNJAM_REVERSE_POWER); }   // shot sequence reverse
    public void holdBack()   { motor.setPower(-HOLD_POWER); }  // keep a staged ball from creeping up
    public void stop()       { motor.setPower(0); }
    public boolean isOn()    { return motor.getPower() != 0; }

    public void openStop()   { stopServo.setPosition(STOP_OPEN); }     // ONLY during a shot sequence
    public void closeStop()  { stopServo.setPosition(STOP_CLOSED); }


    //==[IVY COMMANDS — FOR AUTONOMOUS]=============================================================

    public Command feedCommand() { return instant(this::feed); }
    public Command stopCommand() { return instant(this::stop); }
    public Command openStopCommand()  { return instant(this::openStop); }
    public Command closeStopCommand() { return instant(this::closeStop); }
}
