package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.AllianceLight;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.Locale;

/*
 * ╔══════════════════════════════════════════════════════════════════════════════════════════════╗
 * ║  SHOOT AND PARK — SHARED CODE                                                                ║
 * ║  Not an auto by itself. BlueShootAndPark and RedShootAndPark use this.                       ║
 * ║  ➜ To change WHERE the robot starts/parks, edit those two files.                             ║
 * ║  ➜ To change the shooting timing/preset (both alliances), edit SETTINGS below.               ║
 * ╚══════════════════════════════════════════════════════════════════════════════════════════════╝
 *
 *  BEFORE INIT:  place the robot on the start pose with the turret pointed STRAIGHT FORWARD
 *                (INIT makes that turret position 0°).
 *
 *  LIVE TUNING:  FTC Dashboard → Configuration → "Shoot and Park Auto". Changes apply the next
 *  time the auto starts; copy good values back into SETTINGS below.
 *
 *  ROUTINE
 *   1. Turret, hood, and flywheel set from the dpad UP preset (ShooterConstants.PRESETS) — immediately
 *   2. Wait for the flywheel to reach speed (or SPIN_UP_TIMEOUT_MS)
 *   3. Shot sequence — same as TeleOp, times from subsystems/Transfer:
 *        FIRE (transfer + intake forward) → quick UNJAM reverse → CLEAR forward again
 *   4. Stop the intake, transfer, and flywheel
 *   5. Wait until PARK_AT_MS after the start (gives our partner room), then drive to park:
 *      straight line off the wall, then a curve
 *   6. When stopped, hand the final position, alliance, and turret zero to TeleOp
 */
@Config("Shoot and Park Auto")
public abstract class ShootAndParkBase extends OpMode {

    //==[SETTINGS — both alliances, live-editable in FTC Dashboard]=================================

    // the shot from the start spot uses a TeleOp dpad preset (turret + hood + RPM from
    // ShooterConstants.PRESETS):  0 = DOWN   1 = LEFT   2 = UP   3 = RIGHT
    public static int SHOT_PRESET_ROW = 2;                  // dpad UP

    // timing
    public static double SPIN_UP_TIMEOUT_MS = 3000;         // max wait for the flywheel before shooting anyway
    public static double PARK_AT_MS = 12000;                // don't start driving to park before this time
                                                            // after START (0 = park right after shooting)


    //==[SETUP FROM BLUE / RED FILE]================================================================

    private final boolean blueAlliance;
    private final Pose startPose;
    private final Pose driveOut;        // end of path 1
    private final Pose curveControl;    // bends path 2
    private final Pose parkPose;        // end of path 2

    protected ShootAndParkBase(boolean blueAlliance,
                               Pose startPose, Pose driveOut, Pose curveControl, Pose parkPose) {
        this.blueAlliance = blueAlliance;
        this.startPose = startPose;
        this.driveOut = driveOut;
        this.curveControl = curveControl;
        this.parkPose = parkPose;
    }


    //==[PATHS]=====================================================================================

    // path 1: short straight line off the wall
    private Path driveOutPath() {
        return line(startPose, driveOut).linear(startPose, driveOut);
    }

    // path 2: curve over to park, turning to the park heading on the way
    private Path curveToParkPath() {
        return curve(driveOut, curveControl, parkPose).linear(driveOut, parkPose);
    }


    //==[ROUTINE]===================================================================================

    private Command autoRoutine() {
        return sequential(
                // ---- shoot from the start spot ----
                instant(() -> shooter.applyPreset(SHOT_PRESET_ROW)),   // same as pressing dpad up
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

                // ---- park (not before PARK_AT_MS) ----
                waitUntil(() -> autoTimer.milliseconds() >= PARK_AT_MS),
                follow(follower, path(driveOutPath(), curveToParkPath()))
        );
    }


    //==[HARDWARE + STATE]==========================================================================

    private Follower follower;
    private Shooter shooter;
    private Intake intake;
    private Transfer transfer;
    private boolean started = false;
    private final ElapsedTime autoTimer = new ElapsedTime();   // time since START


    // =============================================================================================
    //  OPMODE LIFECYCLE
    // =============================================================================================

    private AllianceLight allianceLight;   // goBILDA RGB light: blue / red for our alliance

    @Override
    public void init() {
        Scheduler.reset();   // the scheduler is static: clear anything left over from the last OpMode

        follower = Constants.create(hardwareMap);
        allianceLight = new AllianceLight(hardwareMap);
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);

        // the turret must be set STRAIGHT FORWARD before INIT; this makes that 0° for auto and TeleOp
        shooter.zeroTurret();
    }

    @Override
    public void init_loop() {
        allianceLight.show(blueAlliance);
        telemetry.addLine("════════ " + (blueAlliance ? "BLUE" : "RED") + " SHOOT AND PARK ════════");
        telemetry.addLine("Robot on the start spot, turret pointed STRAIGHT FORWARD.");
    }

    @Override
    public void start() {
        started = true;
        autoTimer.reset();
        follower.setPose(startPose);
        follower.update();

        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
        shooter.update();

        Pose pose = follower.pose();
        telemetry.addData("Position", String.format(Locale.US, "x %.1f   y %.1f   heading %.0f°",
                pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Flywheel RPM", String.format(Locale.US, "%.0f / %.0f target",
                shooter.getCurrentRpm(), shooter.getTargetRpm()));
        telemetry.addData("Turret", String.format(Locale.US, "%.1f° / %.1f° target",
                shooter.getTurretAngleDeg(), shooter.getTurretTargetDeg()));
        telemetry.addData("Intake", String.format(Locale.US, "%.2f", intake.getPower()));
    }

    @Override
    public void stop() {
        if (allianceLight != null) allianceLight.off();
        // hand our final position, alliance, and turret zero to TeleOp (only if auto actually ran)
        if (started) {
            OpModeStorage.autonomousEndPose = follower.pose();
            OpModeStorage.blueAlliance = blueAlliance;
            OpModeStorage.turretZeroedByAuto = true;
        }
    }
}
