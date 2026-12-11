package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.FieldConstants;
import org.firstinspires.ftc.teamcode.subsystems.AllianceLight;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Ramp;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

import java.util.Locale;

/*
 * ╔══════════════════════════════════════════════════════════════════════════════════════════════╗
 * ║  SHOOT + PARK AUTO — SHARED CODE (not an auto by itself)                                     ║
 * ║  Every "Shoot + Park" auto is a tiny file that gives: the start spot + the path legs (RED).  ║
 * ║  The BLUE copy uses the same legs, rotated 180° around the field center automatically.      ║
 * ╚══════════════════════════════════════════════════════════════════════════════════════════════╝
 *
 *  BEFORE INIT: robot on the start spot, turret pointed STRAIGHT FORWARD (INIT makes that 0°).
 *
 *  ROUTINE (all numbers in AutoShots)
 *   1. Load the start spot's TeleOp preset (turret + hood + RPM, same as TeleOp), flywheel spins up
 *   2. WAIT_TO_SHOOT autos only: wait until WAIT_TO_SHOOT_AT_SEC (flywheel keeps spinning)
 *   3. Wait for the flywheel to reach speed, then SETTLE_SEC more so it levels off
 *   4. Open the ball stop, feed (transfer + intake) for FIRE_SEC, reverse the transfer for
 *      UNJAM_SEC, forward again for CLEAR_SEC, close the stop
 *   5. WAIT_TO_MOVE autos only: wait until WAIT_TO_MOVE_AT_SEC
 *   6. Drive the legs to park, then hand the position, alliance, and turret zero to TeleOp
 *  Times count from the START of auto (30 s long), so they're the same every match.
 */
public abstract class ShootParkAuto extends OpMode {

    //==[START SPOTS — which AutoShots numbers to use]==============================================

    protected enum Spot { FAR, CLOSE, STRAIGHT }

    //==[TIMING VARIANTS]===========================================================================

    protected enum Timing {
        NOW,             // shoot right away, drive right away
        WAIT_TO_MOVE,    // shoot right away, start driving at WAIT_TO_MOVE_AT_SEC
        WAIT_TO_SHOOT    // shoot at WAIT_TO_SHOOT_AT_SEC, then drive right away
    }


    //==[PATH LEGS — copied from the visualizer .json (RED side)]==================================

    public static final class Leg {
        final double x, y;            // where this leg ENDS (red side)
        final String heading;         // "linear", "tangent", "reverse", "constant"
        final double startDeg, endDeg;

        private Leg(double x, double y, String heading, double startDeg, double endDeg) {
            this.x = x; this.y = y; this.heading = heading; this.startDeg = startDeg; this.endDeg = endDeg;
        }
    }

    /** heading turns smoothly from startDeg to endDeg (visualizer "linear") */
    protected static Leg linear(double x, double y, double startDeg, double endDeg) {
        return new Leg(x, y, "linear", startDeg, endDeg);
    }
    /** robot faces the way it drives (visualizer "tangential") */
    protected static Leg tangent(double x, double y) { return new Leg(x, y, "tangent", 0, 0); }
    /** robot drives BACKWARDS along the line (visualizer "tangential" + reverse) */
    protected static Leg reverse(double x, double y) { return new Leg(x, y, "reverse", 0, 0); }
    /** robot holds one heading the whole leg */
    protected static Leg constant(double x, double y, double deg) { return new Leg(x, y, "constant", deg, deg); }


    //==[SETUP FROM EACH AUTO FILE]=================================================================

    private final String name;
    private final boolean blueAlliance;
    private final Spot spot;
    private final Timing timing;
    private final Pose startPose;       // already rotated for blue
    private final Leg[] legs;           // red side

    protected ShootParkAuto(String name, boolean blueAlliance, Spot spot, Timing timing,
                            Pose redStart, Leg... legs) {
        this.name = name;
        this.blueAlliance = blueAlliance;
        this.spot = spot;
        this.timing = timing;
        this.startPose = FieldConstants.forAlliance(redStart, blueAlliance);
        this.legs = legs;
    }


    //==[BUILDING THE PATHS]========================================================================

    private Pose sidePose(double x, double y) {
        return FieldConstants.forAlliance(new Pose(x, y, 0), blueAlliance);
    }

    private double sideHeading(double redDeg) {
        return Math.toRadians(blueAlliance ? redDeg + 180 : redDeg);
    }

    // Each leg is its own follow, so the robot comes to a full stop at every corner.
    // Before a leg that needs a different heading, the robot first TURNS IN PLACE to that heading,
    // so every leg is a plain straight drive (turning while driving a short leg made it overshoot).
    private Command parkDrive() {
        Path[] paths = parkLegs();
        java.util.List<Command> steps = new java.util.ArrayList<>();
        Pose from = startPose;
        double heading = startPose.heading();
        for (int i = 0; i < paths.length; i++) {
            final int legNum = i + 1;
            Pose to = sidePose(legs[i].x, legs[i].y);
            double legStart = legStartHeading(legs[i], from, to);
            if (AutoShots.TURN_BEFORE_LEG && Math.abs(angleDiff(legStart, heading)) > Math.toRadians(5)) {
                final Pose turnPose = new Pose(from.x(), from.y(), legStart);
                steps.add(instant(() -> {
                    status = "turning before leg " + legNum;
                    follower.hold(turnPose);
                }));
                steps.add(waitUntil(() -> Math.abs(angleDiff(turnPose.heading(), follower.pose().heading()))
                                < Math.toRadians(AutoShots.TURN_TOLERANCE_DEG))
                        .raceWith(waitMs(AutoShots.TURN_TIMEOUT_MS)));
            }
            final int legIndex = i;
            final Pose legFrom = from, legTo = to;
            steps.add(instant(() -> {
                status = "driving to park (leg " + legNum + "/" + paths.length + ")";
                startMeasuring(legIndex, paths.length, legFrom, legTo);
            }));
            steps.add(follow(follower, paths[i]));
            heading = legEndHeading(legs[i], from, to);
            from = to;
        }
        return sequential(steps.toArray(new Command[0]));
    }

    // heading (radians, this alliance) the robot must face at the START / END of a leg
    private double legStartHeading(Leg leg, Pose from, Pose to) {
        switch (leg.heading) {
            case "linear":   return sideHeading(leg.startDeg);
            case "constant": return sideHeading(leg.endDeg);
            default:         return travelHeading(leg, from, to);
        }
    }
    private double legEndHeading(Leg leg, Pose from, Pose to) {
        switch (leg.heading) {
            case "linear":
            case "constant": return sideHeading(leg.endDeg);
            default:         return travelHeading(leg, from, to);
        }
    }
    private static double travelHeading(Leg leg, Pose from, Pose to) {
        double dir = Math.atan2(to.y() - from.y(), to.x() - from.x());
        return leg.heading.equals("reverse") ? dir + Math.PI : dir;
    }
    private static double angleDiff(double a, double b) {
        return Math.atan2(Math.sin(a - b), Math.cos(a - b));   // a - b, wrapped to -180..180
    }

    private Path[] parkLegs() {
        Path[] paths = new Path[legs.length];
        Pose from = startPose;
        for (int i = 0; i < legs.length; i++) {
            Leg leg = legs[i];
            Pose to = sidePose(leg.x, leg.y);
            Path p = line(from, to);
            switch (leg.heading) {
                case "linear":   p = p.linear(sideHeading(leg.startDeg), sideHeading(leg.endDeg)); break;
                case "constant": p = p.constant(sideHeading(leg.endDeg)); break;
                case "reverse":  p = p.reverseTangent(); break;
                default:         p = p.tangent(); break;
            }
            paths[i] = p;
            from = to;
        }
        return paths;
    }


    //==[ROUTINE]===================================================================================

    private Command autoRoutine() {
        double shootAt = timing == Timing.WAIT_TO_SHOOT ? AutoShots.WAIT_TO_SHOOT_AT_SEC : 0;
        double driveAt = timing == Timing.WAIT_TO_MOVE ? AutoShots.WAIT_TO_MOVE_AT_SEC : 0;

        return sequential(
                // ---- 1. aim + spin up ----
                instant(() -> shooter.applyPreset(presetRow())),   // turret + hood + RPM, same as the TeleOp preset
                shooter.spinUp(),

                // ---- 2. (wait-to-shoot autos) hold until it's time to shoot ----
                instant(() -> status = shootAt > 0 ? "waiting to shoot" : "spinning up"),
                waitUntil(() -> autoTimer.seconds() >= shootAt),

                // ---- 3. at speed, then let it level off ----
                instant(() -> status = "spinning up"),
                shooter.waitForSpeed().raceWith(waitMs(AutoShots.SPIN_UP_TIMEOUT_MS)),
                waitMs(AutoShots.SETTLE_SEC * 1000),

                // ---- 4. shoot ----
                instant(() -> status = "SHOOTING"),
                transfer.openStopCommand(),
                waitMs(Transfer.STOP_OPEN_SEC * 1000),
                intake.feed(),
                transfer.feedCommand(),
                waitMs(AutoShots.FIRE_SEC * 1000),
                instant(() -> status = "UNJAM (reverse)"),
                intake.stop(),                                  // UNJAM: reverse to free a stuck ball
                instant(transfer::unjam),
                waitMs(AutoShots.UNJAM_SEC * 1000),
                instant(() -> status = "CLEAR (forward again)"),
                intake.feed(),                                  // CLEAR: forward again to launch it
                transfer.feedCommand(),
                waitMs(AutoShots.CLEAR_SEC * 1000),
                intake.stop(),
                transfer.stopCommand(),
                transfer.closeStopCommand(),
                shooter.stop(),

                // ---- 5. (wait-to-move autos) hold until it's time to drive ----
                instant(() -> status = driveAt > 0 ? "waiting to park" : "driving to park"),
                waitUntil(() -> autoTimer.seconds() >= driveAt),

                // ---- 6. park ----
                instant(() -> status = "driving to park"),
                parkDrive(),
                instant(() -> status = "PARKED")
        );
    }

    private int presetRow() {
        switch (spot) {
            case CLOSE:    return AutoShots.CLOSE_PRESET_ROW;
            case STRAIGHT: return AutoShots.STRAIGHT_PRESET_ROW;
            default:       return AutoShots.FAR_PRESET_ROW;
        }
    }


    //==[HARDWARE + STATE]==========================================================================

    private Follower follower;
    private Shooter shooter;
    private Intake intake;
    private Transfer transfer;
    private AllianceLight allianceLight;

    private final ElapsedTime autoTimer = new ElapsedTime();   // time since START
    private boolean started = false;
    private String status = "shooting";

    //==[OVERSHOOT MEASUREMENT — shown on telemetry after each leg]=================================
    // For each leg: how far PAST its end point the robot went (along the leg), where it settled,
    // and its top speed. Positive = past the point, negative = short of it.
    private double[] legPast, legSettled, legTopSpeed;
    private Pose measFrom, measTo;
    private int measLeg = -1;

    private void startMeasuring(int leg, int count, Pose from, Pose to) {
        if (legPast == null) {
            legPast = new double[count]; legSettled = new double[count]; legTopSpeed = new double[count];
            java.util.Arrays.fill(legPast, Double.NaN); java.util.Arrays.fill(legSettled, Double.NaN);
        }
        if (measLeg >= 0) legSettled[measLeg] = alongLeg();   // previous leg: where it ended up
        measLeg = leg; measFrom = from; measTo = to;
        legPast[leg] = Double.NEGATIVE_INFINITY;
    }

    // robot position along the current leg, measured from its END point (+ = past it)
    private double alongLeg() {
        double dx = measTo.x() - measFrom.x(), dy = measTo.y() - measFrom.y();
        double len = Math.hypot(dx, dy);
        if (len < 1e-6) return 0;
        Pose p = follower.pose();
        return ((p.x() - measTo.x()) * dx + (p.y() - measTo.y()) * dy) / len;
    }

    private void updateMeasuring() {
        if (measLeg < 0) return;
        legPast[measLeg] = Math.max(legPast[measLeg], alongLeg());
        legTopSpeed[measLeg] = Math.max(legTopSpeed[measLeg], follower.velocity().toVector2D().magnitude());
        telemetry.addLine();
        telemetry.addLine("──── OVERSHOOT PER LEG (+ = past the point, inches) ────");
        for (int i = 0; i < legPast.length; i++) {
            if (Double.isNaN(legPast[i])) continue;
            double settled = i == measLeg ? alongLeg() : legSettled[i];
            telemetry.addLine(String.format(Locale.US, "Leg %d:  max past %+.1f   settled %+.1f   top speed %.0f in/s",
                    i + 1, Math.max(0, legPast[i]), settled, legTopSpeed[i]));
        }
    }


    // =============================================================================================
    //  OPMODE LIFECYCLE
    // =============================================================================================

    @Override
    public void init() {
        Scheduler.reset();   // the scheduler is static: clear anything left over from the last OpMode

        // tell TeleOp our alliance right away — even if this auto is stopped before it starts
        OpModeStorage.blueAlliance = blueAlliance;

        follower = Constants.create(hardwareMap);
        allianceLight = new AllianceLight(hardwareMap);
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        new Ramp(hardwareMap);   // holds the flower ramp UP for the whole auto (servos stay powered)

        // the turret must be set STRAIGHT FORWARD before INIT; this makes that 0° for auto and TeleOp
        shooter.zeroTurret();
    }

    @Override
    public void init_loop() {
        allianceLight.show(blueAlliance);

        telemetry.addLine("════════ " + name + " ════════");
        org.firstinspires.ftc.teamcode.pedro.PathBraking.apply();   // Dashboard changes apply live in INIT
        telemetry.addLine("Path Braking: " + org.firstinspires.ftc.teamcode.pedro.PathBraking.status());
        telemetry.addData("Timing", timing == Timing.WAIT_TO_SHOOT
                ? String.format(Locale.US, "WAIT, shoot at %.0f s, then park", AutoShots.WAIT_TO_SHOOT_AT_SEC)
                : timing == Timing.WAIT_TO_MOVE
                ? String.format(Locale.US, "shoot now, WAIT, drive at %.0f s", AutoShots.WAIT_TO_MOVE_AT_SEC)
                : "shoot now, then park");
        telemetry.addLine();
        telemetry.addData("Start spot", String.format(Locale.US, "%s  (x %.1f, y %.1f, %.0f°)",
                spot, startPose.x(), startPose.y(), Math.toDegrees(startPose.heading())));
        telemetry.addLine("Turret pointed STRAIGHT FORWARD before INIT.");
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
        telemetry.addData("Status", status);
        telemetry.addData("Time", String.format(Locale.US, "%.1f s", autoTimer.seconds()));
        telemetry.addData("Position", String.format(Locale.US, "x %.1f   y %.1f   heading %.0f°",
                pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        telemetry.addData("Flywheel RPM", String.format(Locale.US, "%.0f / %.0f target",
                shooter.getCurrentRpm(), shooter.getTargetRpm()));
        telemetry.addData("Turret", String.format(Locale.US, "%.1f° / %.1f° target",
                shooter.getTurretAngleDeg(), shooter.getTurretTargetDeg()));
        if (shooter.getTurretFault() != null) {
            telemetry.addLine("⛔ TURRET SHUT OFF: " + shooter.getTurretFault());
        }
        updateMeasuring();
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
