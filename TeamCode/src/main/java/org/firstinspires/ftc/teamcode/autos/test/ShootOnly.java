package org.firstinspires.ftc.teamcode.autos.test;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.subsystems.AllianceLight;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Ramp;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

import java.util.Locale;

/*
 * ╔══════════════════════════════════════════════════════════════════════════════════════════════╗
 * ║  SHOOT ONLY — turret right, shoot the preloads, don't drive                                  ║
 * ╚══════════════════════════════════════════════════════════════════════════════════════════════╝
 *
 *  INIT:   X = blue   B = red   (either gamepad) — sets the alliance light and tells TeleOp
 *  BEFORE INIT: turret pointed STRAIGHT FORWARD (INIT makes that turret position 0°).
 *
 *  ROUTINE
 *   1. Turret, hood, and flywheel from the RIGHT BUMPER preset (turret -44° = RIGHT)
 *   2. Wait for the flywheel to reach speed (or SPIN_UP_TIMEOUT_MS)
 *   3. Shot sequence — same as TeleOp, times from subsystems/Transfer:
 *        FIRE (transfer + intake forward) → quick UNJAM reverse → CLEAR forward again
 *   4. Stop. The robot never drives.
 *
 *  The drivetrain isn't used, so TeleOp starts from its default start pose (relocalize with
 *  gamepad 1 dpad left/right if needed).
 */
@Config("Shoot Only Auto")
@Autonomous(name = "Test - Shoot Only (no driving, turret right)", group = "Test")
public class ShootOnly extends OpMode {

    //==[SETTINGS — live-editable in FTC Dashboard]=================================================

    // turret + hood + RPM from a TeleOp preset (ShooterConstants.PRESETS):
    //   0 = DOWN   1 = LEFT (turret right, -43°)   2 = UP   3 = RIGHT (turret left, +43°)
    public static int SHOT_PRESET_ROW = 1;                  // RIGHT BUMPER preset — turret points right
    public static double SPIN_UP_TIMEOUT_MS = 3000;         // max wait for the flywheel before shooting anyway


    //==[ROUTINE]===================================================================================

    private Command autoRoutine() {
        return sequential(
                // ---- aim + spin up ----
                instant(() -> shooter.applyPreset(SHOT_PRESET_ROW)),
                shooter.spinUp(),
                shooter.waitForSpeed().raceWith(waitMs(SPIN_UP_TIMEOUT_MS)),

                // ---- shot sequence (same as TeleOp) ----
                transfer.openStopCommand(),                      // OPEN the ball stop
                waitMs(Transfer.STOP_OPEN_SEC * 1000),
                intake.feed(),                                   // FIRE
                transfer.feedCommand(),
                waitMs(Transfer.FIRE_SEC * 1000),
                intake.stop(),                                   // UNJAM: quick reverse
                instant(transfer::unjam),
                waitMs(Transfer.UNJAM_REVERSE_SEC * 1000),
                intake.feed(),                                   // CLEAR: forward again
                transfer.feedCommand(),
                waitMs(Transfer.CLEAR_SEC * 1000),
                intake.stop(),
                transfer.stopCommand(),
                transfer.closeStopCommand(),                     // close the ball stop again
                shooter.stop(),
                instant(() -> done = true)
        );
    }


    //==[HARDWARE + STATE]==========================================================================

    private Shooter shooter;
    private Intake intake;
    private Transfer transfer;
    private AllianceLight allianceLight;

    private boolean blueAlliance = OpModeStorage.blueAlliance;
    private boolean started = false;
    private boolean done = false;


    // =============================================================================================
    //  OPMODE LIFECYCLE
    // =============================================================================================

    @Override
    public void init() {
        Scheduler.reset();   // the scheduler is static: clear anything left over from the last OpMode

        allianceLight = new AllianceLight(hardwareMap);
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        new Ramp(hardwareMap);   // holds the flower ramp UP

        // the turret must be set STRAIGHT FORWARD before INIT; this makes that 0° for auto and TeleOp
        shooter.zeroTurret();
    }

    @Override
    public void init_loop() {
        if (gamepad1.x || gamepad2.x) blueAlliance = true;
        if (gamepad1.b || gamepad2.b) blueAlliance = false;
        allianceLight.show(blueAlliance);

        telemetry.addLine("════════ SHOOT ONLY (turret right) ════════");
        telemetry.addData("Alliance (X = blue, B = red)", blueAlliance ? "BLUE" : "RED");
        telemetry.addLine("Turret pointed STRAIGHT FORWARD before INIT. The robot won't drive.");
    }

    @Override
    public void start() {
        started = true;
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        Scheduler.execute();
        shooter.update();

        telemetry.addData("Status", done ? "DONE — shots fired" : "shooting…");
        telemetry.addData("Flywheel RPM", String.format(Locale.US, "%.0f / %.0f target",
                shooter.getCurrentRpm(), shooter.getTargetRpm()));
        telemetry.addData("Turret", String.format(Locale.US, "%.1f° / %.1f° target",
                shooter.getTurretAngleDeg(), shooter.getTurretTargetDeg()));
        if (shooter.getTurretFault() != null) {
            telemetry.addLine("⛔ TURRET SHUT OFF: " + shooter.getTurretFault());
        }
    }

    @Override
    public void stop() {
        if (allianceLight != null) allianceLight.off();
        // hand the alliance and turret zero to TeleOp (no pose — the robot didn't drive)
        OpModeStorage.blueAlliance = blueAlliance;
        if (started) OpModeStorage.turretZeroedByAuto = true;
    }
}
