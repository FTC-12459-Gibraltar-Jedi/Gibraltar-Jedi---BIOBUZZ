package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.AllianceLight;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

import java.util.Locale;

/*
 * ╔══════════════════════════════════════════════════════════════════════════════════════════════╗
 * ║  CORNER SHOOT — SHARED CODE                                                                  ║
 * ║  Not an auto by itself. BlueCornerShoot and RedCornerShoot use this.                         ║
 * ║  ➜ To change WHERE the robot starts/drives, edit those two files.                            ║
 * ║  ➜ To change the preset or timing (both alliances), edit SETTINGS below.                     ║
 * ╚══════════════════════════════════════════════════════════════════════════════════════════════╝
 *
 *  BEFORE INIT:  robot in the corner start pose, turret pointed STRAIGHT FORWARD
 *                (INIT makes that turret position 0°).
 *
 *  ROUTINE
 *   1. Hood + flywheel from the dpad RIGHT preset, turret to SHOT_TURRET_DEG (40° left)
 *   2. Wait for the flywheel to reach speed (or SPIN_UP_TIMEOUT_MS)
 *   3. Shot sequence — same as TeleOp, times from subsystems/Transfer:
 *        FIRE (transfer + intake forward) → quick UNJAM reverse → CLEAR forward again
 *   4. Stop everything, then drive to park: out of the corner, up the field, over to park
 *      (three straight lines)
 *   5. When stopped, hand the final position, alliance, and turret zero to TeleOp
 */
@Config("Corner Shoot Auto")
public abstract class CornerShootBase extends OpMode {

    //==[SETTINGS — both alliances, live-editable in FTC Dashboard]=================================

    // hood + RPM come from a TeleOp dpad preset (ShooterConstants.PRESETS):
    //   0 = DOWN   1 = LEFT   2 = UP   3 = RIGHT
    public static int SHOT_PRESET_ROW = 3;                  // dpad RIGHT
    // the turret angle is set separately so tuning it here doesn't change TeleOp's preset
    public static double SHOT_TURRET_DEG = 40;              // + = left (preset RIGHT is 43°)
    public static double SPIN_UP_TIMEOUT_MS = 3000;         // max wait for the flywheel before shooting anyway


    //==[SETUP FROM BLUE / RED FILE]================================================================

    private final boolean blueAlliance;
    private final Pose startPose;
    private final Pose driveOut;        // end of path 1
    private final Pose driveUp;         // end of path 2
    private final Pose parkPose;        // end of path 3

    protected CornerShootBase(boolean blueAlliance, Pose startPose, Pose driveOut, Pose driveUp,
                              Pose parkPose) {
        this.blueAlliance = blueAlliance;
        this.startPose = startPose;
        this.driveOut = driveOut;
        this.driveUp = driveUp;
        this.parkPose = parkPose;
    }


    //==[PATHS — FROM THE PEDRO VISUALIZER]=========================================================
    // Each line holds its END pose's heading the whole way (constant heading).

    // path 1: straight line out of the corner
    private Path driveOutPath() {
        return line(startPose, driveOut).constant(driveOut);
    }

    // path 2: straight line up the field
    private Path driveUpPath() {
        return line(driveOut, driveUp).constant(driveUp);
    }

    // path 3: short line over to park
    private Path parkPath() {
        return line(driveUp, parkPose).constant(parkPose);
    }


    //==[ROUTINE]===================================================================================

    private Command autoRoutine() {
        return sequential(
                // ---- aim + spin up ----
                instant(() -> {
                    shooter.applyPreset(SHOT_PRESET_ROW);        // hood + RPM
                    shooter.setTurretTargetDeg(SHOT_TURRET_DEG); // turret angle for this auto
                }),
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

                // ---- park ----
                follow(follower, path(driveOutPath(), driveUpPath(), parkPath()))
        );
    }


    //==[HARDWARE + STATE]==========================================================================

    private Follower follower;
    private Shooter shooter;
    private Intake intake;
    private Transfer transfer;
    private AllianceLight allianceLight;
    private boolean started = false;


    // =============================================================================================
    //  OPMODE LIFECYCLE
    // =============================================================================================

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
        telemetry.addLine("════════ " + (blueAlliance ? "BLUE" : "RED") + " CORNER SHOOT ════════");
        telemetry.addLine("Robot in the corner start spot, turret pointed STRAIGHT FORWARD.");
    }

    @Override
    public void start() {
        started = true;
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
        if (shooter.getTurretFault() != null) {
            telemetry.addLine("⛔ TURRET SHUT OFF: " + shooter.getTurretFault());
        }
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
