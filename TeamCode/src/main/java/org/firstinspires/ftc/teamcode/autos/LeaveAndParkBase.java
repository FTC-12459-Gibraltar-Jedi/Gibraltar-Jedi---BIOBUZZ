package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.AllianceLight;
import org.firstinspires.ftc.teamcode.subsystems.Ramp;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

import java.util.Locale;

/*
 * ╔══════════════════════════════════════════════════════════════════════════════════════════════╗
 * ║  LEAVE AND PARK — SHARED CODE                                                                ║
 * ║  Not an auto by itself. BlueLeaveAndPark and RedLeaveAndPark use this.                       ║
 * ║  ➜ To change WHERE the robot starts/parks, edit those two files, not this one.               ║
 * ╚══════════════════════════════════════════════════════════════════════════════════════════════╝
 *
 *  INIT MENU (gamepad 1)
 *   Dpad up / down ...... pick the row (Start or End)
 *   Dpad left / right ... change the option on that row
 *
 *  Drives from the chosen start to the chosen park spot, then hands the final position and
 *  alliance to TeleOp. If that start has a WAYPOINT, it drives to the waypoint first.
 */
public abstract class LeaveAndParkBase extends OpMode {

    //==[MENU OPTIONS]==============================================================================
    // Names shown on the Driver Station, in the same order as the poses passed in below.

    private static final String[] START_NAMES = { "Left Close", "Right Close", "Right Far" };
    private static final String[] PARK_NAMES  = { "Park Left", "Park Right" };


    //==[SETUP FROM BLUE / RED FILE]================================================================

    private final boolean blueAlliance;
    private final Pose[] startPoses;
    private final Pose[] waypoints;     // one per start; null = drive straight to park
    private final Pose[] parkPoses;

    protected LeaveAndParkBase(boolean blueAlliance,
                               Pose leftCloseStart, Pose leftCloseWaypoint,
                               Pose rightCloseStart, Pose rightCloseWaypoint,
                               Pose rightFarStart, Pose rightFarWaypoint,
                               Pose parkLeft, Pose parkRight) {
        this.blueAlliance = blueAlliance;
        this.startPoses = new Pose[] { leftCloseStart, rightCloseStart, rightFarStart };
        this.waypoints = new Pose[] { leftCloseWaypoint, rightCloseWaypoint, rightFarWaypoint };
        this.parkPoses = new Pose[] { parkLeft, parkRight };
    }


    //==[STATE]=====================================================================================

    private Follower follower;

    private int start = 0;                  // chosen start option
    private int park = 0;                   // chosen park option
    private boolean editingStart = true;    // which menu row the cursor is on
    private boolean started = false;


    //==[PATH]======================================================================================

    private Command leaveAndPark() {
        Pose from = startPoses[start];
        Pose via = waypoints[start];
        Pose to = parkPoses[park];

        // no waypoint: one straight line, turning smoothly from the start heading to the park heading
        if (via == null) {
            return follow(follower, line(from, to).linear(from, to));
        }

        // waypoint: drive out to it and STOP, then over to park holding the park heading
        // (two separate follows so it doesn't carry speed through the waypoint and overshoot)
        return sequential(
                follow(follower, line(from, via).linear(from, via)),
                follow(follower, line(via, to).constant(to))
        );
    }


    // =============================================================================================
    //  OPMODE LIFECYCLE
    // =============================================================================================

    private AllianceLight allianceLight;   // goBILDA RGB light: blue / red for our alliance

    @Override
    public void init() {
        Scheduler.reset();   // the scheduler is static: clear anything left over from the last OpMode
        follower = Constants.create(hardwareMap);
        allianceLight = new AllianceLight(hardwareMap);
        new Ramp(hardwareMap);       // holds the flower ramp UP for the whole auto
        new Transfer(hardwareMap);   // keeps the ball stop closed

        // tell TeleOp our alliance right away — even if this auto is stopped before it starts
        OpModeStorage.blueAlliance = blueAlliance;
    }

    @Override
    public void init_loop() {
        allianceLight.show(blueAlliance);
        // ---- menu controls ----
        if (gamepad1.dpadUpWasPressed() || gamepad1.dpadDownWasPressed()) editingStart = !editingStart;

        int step = 0;
        if (gamepad1.dpadRightWasPressed()) step = 1;
        if (gamepad1.dpadLeftWasPressed())  step = -1;
        if (step != 0) {
            if (editingStart) {
                start = Math.floorMod(start + step, startPoses.length);
            } else {
                park = Math.floorMod(park + step, parkPoses.length);
            }
        }

        // ---- menu display ----
        telemetry.addLine("════════ " + (blueAlliance ? "BLUE" : "RED") + " LEAVE AND PARK ════════");
        org.firstinspires.ftc.teamcode.pedro.PathBraking.apply();   // Dashboard changes apply live in INIT
        telemetry.addLine("Path Braking: " + org.firstinspires.ftc.teamcode.pedro.PathBraking.status());
        telemetry.addLine("Dpad up/down = pick row, left/right = change");
        telemetry.addLine();
        telemetry.addLine((editingStart ? " ▶ " : "    ") + "Start:  " + START_NAMES[start]);
        telemetry.addLine((editingStart ? "    " : " ▶ ") + "End:    " + PARK_NAMES[park]);
    }

    @Override
    public void start() {
        started = true;
        follower.setPose(startPoses[start]);
        follower.update();

        schedule(leaveAndPark());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        Pose pose = follower.pose();
        telemetry.addData("Route", START_NAMES[start] + "  →  " + PARK_NAMES[park]);
        telemetry.addData("Position", String.format(Locale.US, "x %.1f   y %.1f   heading %.0f°",
                pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        telemetry.addData("Follower Mode", follower.mode());
    }

    @Override
    public void stop() {
        if (allianceLight != null) allianceLight.off();
        // hand our position and alliance to TeleOp so it's ready to go (only if auto actually ran)
        if (started) {
            OpModeStorage.autonomousEndPose = follower.pose();
            OpModeStorage.blueAlliance = blueAlliance;
        }
    }
}
