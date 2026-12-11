package org.firstinspires.ftc.teamcode.autos.test;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PathBraking;
import org.firstinspires.ftc.teamcode.subsystems.Ramp;

import java.util.Locale;

/*
 * ╔══════════════════════════════════════════════════════════════════════════════════════════════╗
 * ║  DRIVE TEST — drive only, to check path-following accuracy                                   ║
 * ╚══════════════════════════════════════════════════════════════════════════════════════════════╝
 *
 *  Drives three lines (from the Pedro visualizer) one at a time. After each one, telemetry shows
 *  where the robot THINKS it ended up vs. where it was told to go.
 *
 *  How to read it:
 *   • Small telemetry error but the robot is physically off  → odometry/localization problem
 *     (pod offsets, pod type, directions). Measure where it really is with a tape.
 *   • Large telemetry error                                  → path following needs tuning
 *     (Foresight / end constraints in Constants).
 *
 *  BEFORE INIT: place the robot exactly on START_POSE (7.88, 133.14), facing 0°.
 *  Nothing is handed to TeleOp — this is only a test.
 */
@Autonomous(name = "Test - Drive Test (paths only)", group = "Test")
public class DriveTest extends OpMode {

    //==[POSES — FROM THE PEDRO VISUALIZER]=========================================================

    private static final PoseFactory p = PoseFactory.degrees();

    private static final Pose START_POSE  = p.of(7.8791, 133.1416, 0);
    private static final Pose POINT_1     = p.of(34.5978, 106.8863, 0);    // end of path 1
    private static final Pose POINT_2_START = p.of(34.5978, 106.8863, 90); // path 2 starts by turning to 90°
    private static final Pose POINT_2     = p.of(34.7419, 78.696, 90);     // end of path 2
    private static final Pose POINT_3_START = p.of(34.7419, 78.696, 90);
    private static final Pose POINT_3     = p.of(7.9174, 78.9515, 90);     // end of path 3


    //==[PATHS — FROM THE PEDRO VISUALIZER]=========================================================

    private Path path1() { return line(START_POSE, POINT_1).linear(START_POSE, POINT_1); }
    private Path path2() { return line(POINT_2_START, POINT_2).linear(POINT_2_START, POINT_2); }
    private Path path3() { return line(POINT_3_START, POINT_3).linear(POINT_3_START, POINT_3); }


    //==[ROUTINE]===================================================================================
    // Each path is followed on its own so we can record the error at the end of each one.

    private Command testRoutine() {
        return sequential(
                follow(follower, path1()),
                instant(() -> results[0] = errorTo(POINT_1)),
                follow(follower, path2()),
                instant(() -> results[1] = errorTo(POINT_2)),
                follow(follower, path3()),
                instant(() -> results[2] = errorTo(POINT_3))
        );
    }


    //==[STATE]=====================================================================================

    private Follower follower;
    private final String[] results = { "driving…", "—", "—" };


    // =============================================================================================
    //  OPMODE LIFECYCLE
    // =============================================================================================

    @Override
    public void init() {
        Scheduler.reset();   // the scheduler is static: clear anything left over from the last OpMode
        follower = Constants.create(hardwareMap);
        new Ramp(hardwareMap);   // holds the flower ramp UP
    }

    @Override
    public void init_loop() {
        // ---- gamepad 1 changes the path braking settings right here (no Dashboard needed) ----
        if (gamepad1.dpadUpWasPressed())    PathBraking.MAX_PATH_SPEED = stepSpeed(+0.05);
        if (gamepad1.dpadDownWasPressed())  PathBraking.MAX_PATH_SPEED = stepSpeed(-0.05);
        if (gamepad1.dpadRightWasPressed()) PathBraking.MAX_BRAKING_POWER = Math.min(0.5, PathBraking.MAX_BRAKING_POWER + 0.05);
        if (gamepad1.dpadLeftWasPressed())  PathBraking.MAX_BRAKING_POWER = Math.max(0.05, PathBraking.MAX_BRAKING_POWER - 0.05);
        if (gamepad1.rightBumperWasPressed()) PathBraking.BRAKE_AGGRESSION += 0.1;
        if (gamepad1.leftBumperWasPressed())  PathBraking.BRAKE_AGGRESSION = Math.max(0.1, PathBraking.BRAKE_AGGRESSION - 0.1);
        PathBraking.apply();

        telemetry.addLine("════════ DRIVE TEST ════════");
        telemetry.addLine("Path Braking: " + PathBraking.status());
        telemetry.addLine("  GP1 dpad up/down = speed   dpad right/left = braking power   RB/LB = aggression");
        telemetry.addLine("  (resets on app restart — copy good values into PathBraking.java)");
        telemetry.addLine("Place the robot exactly on the start: (7.88, 133.14), facing 0°.");
    }

    @Override
    public void start() {
        follower.setPose(START_POSE);
        follower.update();
        schedule(testRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        Pose pose = follower.pose();
        telemetry.addData("Position", String.format(Locale.US, "x %.2f   y %.2f   heading %.1f°",
                pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addLine();
        telemetry.addLine("──── ERROR AT END OF EACH PATH (where it thinks it is − target) ────");
        telemetry.addData("Path 1", results[0]);
        telemetry.addData("Path 2", results[1]);
        telemetry.addData("Path 3", results[2]);
    }


    //==[HELPERS]===================================================================================

    // speed cap step: 0 means "no limit", so stepping down from no limit starts at 100%
    private static double stepSpeed(double step) {
        double now = PathBraking.MAX_PATH_SPEED > 0 ? PathBraking.MAX_PATH_SPEED : 1.0;
        double next = Math.round((now + step) * 100) / 100.0;
        return next >= 1.0 ? 0 : Math.max(0.3, next);
    }

    // where the robot thinks it is, compared to where it was told to go
    private String errorTo(Pose target) {
        Pose pose = follower.pose();
        double dx = pose.x() - target.x();
        double dy = pose.y() - target.y();
        double dHeading = Math.toDegrees(Math.atan2(Math.sin(pose.heading() - target.heading()),
                Math.cos(pose.heading() - target.heading())));
        return String.format(Locale.US, "off by %.2f in   (x %+.2f, y %+.2f)   heading %+.1f°",
                Math.hypot(dx, dy), dx, dy, dHeading);
    }
}
