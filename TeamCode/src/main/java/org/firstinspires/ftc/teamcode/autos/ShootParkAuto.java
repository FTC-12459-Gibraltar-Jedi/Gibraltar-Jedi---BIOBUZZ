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
import org.firstinspires.ftc.teamcode.subsystems.BallSensor;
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
    protected enum Mode { NORMAL, TIP, FLOWER }
    private final Mode mode;            // TIP = 8 Ball Tip, FLOWER = 8 Ball Flower (see their routines)

    protected ShootParkAuto(String name, boolean blueAlliance, Spot spot, Timing timing,
                            Pose redStart, Leg... legs) {
        this.name = name;
        this.blueAlliance = blueAlliance;
        this.spot = spot;
        this.timing = timing;
        this.startPose = FieldConstants.forAlliance(redStart, blueAlliance);
        this.legs = legs;
        this.mode = Mode.NORMAL;
    }

    // 8 BALL TIP: legs[0] = drive into the corner (intake on, slow), the rest = drive to park
    protected ShootParkAuto(String name, boolean blueAlliance, Pose redStart, Leg cornerLeg, Leg... parkLegs) {
        this.name = name;
        this.blueAlliance = blueAlliance;
        this.spot = Spot.STRAIGHT;
        this.timing = Timing.NOW;
        this.startPose = FieldConstants.forAlliance(redStart, blueAlliance);
        this.legs = new Leg[parkLegs.length + 1];
        this.legs[0] = cornerLeg;
        System.arraycopy(parkLegs, 0, this.legs, 1, parkLegs.length);
        this.mode = Mode.TIP;
    }

    // 8 BALL FLOWER: legs = forward, over, INTO the flower, BACK out, into the corner, park
    protected ShootParkAuto(String name, boolean blueAlliance, Mode mode, Pose redStart, Leg... legs) {
        this.name = name;
        this.blueAlliance = blueAlliance;
        this.spot = Spot.STRAIGHT;
        this.timing = Timing.NOW;
        this.startPose = FieldConstants.forAlliance(redStart, blueAlliance);
        this.legs = legs;
        this.mode = mode;
    }


    //==[BUILDING THE PATHS]========================================================================

    private Pose sidePose(double x, double y) {
        return FieldConstants.forAlliance(new Pose(x, y, 0), blueAlliance);
    }

    private double sideHeading(double redDeg) {
        return Math.toRadians(blueAlliance ? redDeg + 180 : redDeg);
    }

    // CORNER_ROUND_IN > 0: one smooth drive with rounded corners (see roundedPark).
    // CORNER_ROUND_IN = 0: each leg is its own follow, so the robot comes to a full stop at every
    // corner. Before a leg that needs a different heading, it first TURNS IN PLACE to that heading.
    private Command parkDrive(Pose start, Leg[] legs) {
        if (AutoShots.CORNER_ROUND_IN > 0 && legs.length > 1) return roundedPark(start, legs);
        Path[] paths = parkLegs(start, legs);
        java.util.List<Command> steps = new java.util.ArrayList<>();
        Pose from = start;
        double heading = start.heading();
        for (int i = 0; i < paths.length; i++) {
            final int legNum = i + 1;
            Pose to = sidePose(legs[i].x, legs[i].y);
            double legStart = legStartHeading(legs[i], from, to);
            if (AutoShots.TURN_BEFORE_LEG && Math.abs(angleDiff(legStart, heading)) > Math.toRadians(5)) {
                steps.add(turnInPlace(new Pose(from.x(), from.y(), legStart), "turning before leg " + legNum));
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

    // holds the pose's spot and turns to its heading (gives up waiting after TURN_TIMEOUT_MS)
    private Command turnInPlace(Pose pose, String what) {
        return sequential(
                instant(() -> { status = what; follower.hold(pose); }),
                waitUntil(() -> Math.abs(angleDiff(pose.heading(), follower.pose().heading()))
                                < Math.toRadians(AutoShots.TURN_TOLERANCE_DEG))
                        .raceWith(waitMs(AutoShots.TURN_TIMEOUT_MS)));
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

    // ROUNDED CORNERS: every corner point becomes a curve that starts CORNER_ROUND_IN before the
    // corner and ends CORNER_ROUND_IN after it (the corner point is the curve's control point).
    // The straight parts keep each leg's heading setting; on a curve the heading turns smoothly
    // from the last leg's heading to the next leg's. All of it is ONE path, so the robot only
    // brakes and stops at the final park point. The start and park points are exactly as drawn.
    private Command roundedPark(Pose start, Leg[] legs) {
        int n = legs.length;
        Pose[] pts = new Pose[n + 1];                     // start + each leg's end point
        pts[0] = start;
        for (int i = 0; i < n; i++) pts[i + 1] = sidePose(legs[i].x, legs[i].y);

        // how far each corner is rounded: never more than half of either leg it touches
        double[] cut = new double[n + 1];                 // cut[i] = rounding at point i (0 at the ends)
        for (int i = 1; i < n; i++) {
            double in = dist(pts[i - 1], pts[i]), out = dist(pts[i], pts[i + 1]);
            cut[i] = Math.min(AutoShots.CORNER_ROUND_IN, Math.min(in, out) / 2);
        }

        java.util.List<Path> pieces = new java.util.ArrayList<>();
        for (int i = 0; i < n; i++) {
            Leg leg = legs[i];
            Pose a = pts[i], b = pts[i + 1];
            Pose segStart = toward(a, b, cut[i]);         // straight part, trimmed for the corners
            Pose segEnd = toward(b, a, cut[i + 1]);
            if (dist(segStart, segEnd) > 0.5) {
                Path p = line(segStart, segEnd);
                switch (leg.heading) {
                    case "linear":   p = p.linear(sideHeading(leg.startDeg), sideHeading(leg.endDeg)); break;
                    case "constant": p = p.constant(sideHeading(leg.endDeg)); break;
                    case "reverse":  p = p.reverseTangent(); break;
                    default:         p = p.tangent(); break;
                }
                pieces.add(p);
            }
            if (i < n - 1 && cut[i + 1] > 0) {            // the rounded corner at point i+1
                Pose c = pts[i + 1];
                double hIn = legEndHeading(leg, a, c);
                double hOut = legStartHeading(legs[i + 1], c, pts[i + 2]);
                pieces.add(curve(segEnd, c, toward(c, pts[i + 2], cut[i + 1]))
                        .linear(hIn, hIn + angleDiff(hOut, hIn)));   // shortest way round
            }
        }
        Path whole = path(pieces.toArray(new Path[0]));

        final Pose lastFrom = pts[n - 1], end = pts[n];
        return sequential(
                instant(() -> {
                    status = "driving to park (rounded corners)";
                    startMeasuring(0, 1, lastFrom, end);   // overshoot = along the LAST leg
                }),
                follow(follower, whole));
    }

    private static double dist(Pose a, Pose b) { return Math.hypot(b.x() - a.x(), b.y() - a.y()); }

    // the point `d` inches from a toward b
    private static Pose toward(Pose a, Pose b, double d) {
        double len = dist(a, b);
        if (len < 1e-6) return new Pose(a.x(), a.y(), 0);
        return new Pose(a.x() + (b.x() - a.x()) * d / len, a.y() + (b.y() - a.y()) * d / len, 0);
    }

    private Path[] parkLegs(Pose start, Leg[] legs) {
        Path[] paths = new Path[legs.length];
        Pose from = start;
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
        if (mode == Mode.TIP) return tipRoutine();
        if (mode == Mode.FLOWER) return flowerRoutine();
        double shootAt = timing == Timing.WAIT_TO_SHOOT ? AutoShots.WAIT_TO_SHOOT_AT_SEC : 0;
        double driveAt = timing == Timing.WAIT_TO_MOVE ? AutoShots.WAIT_TO_MOVE_AT_SEC : 0;

        return sequential(
                // ---- 1. aim + spin up ----
                instant(() -> shooter.applyPreset(presetRow())),   // turret + hood + RPM, same as the TeleOp preset
                shooter.spinUp(),

                // ---- 2. (wait-to-shoot autos) hold until it's time to shoot ----
                instant(() -> status = shootAt > 0 ? "waiting to shoot" : "spinning up"),
                waitUntil(() -> autoTimer.seconds() >= shootAt),

                // ---- 3 + 4. at speed, settle, shoot ----
                shootVolley(),

                // ---- 5. (wait-to-move autos) hold until it's time to drive ----
                instant(() -> status = driveAt > 0 ? "waiting to park" : "driving to park"),
                waitUntil(() -> autoTimer.seconds() >= driveAt),

                // ---- 6. park ----
                instant(() -> status = "driving to park"),
                parkDrive(startPose, legs),
                instant(() -> status = "PARKED")
        );
    }

    // 8 BALL TIP (all numbers in AutoShots → TIP_...):
    //  1. turret TIP_FIRST_TURRET_DEG (90° right), hood + RPM of the Straight preset → shoot,
    //     then TIP_BACKOUT_SEC with the stop open + transfer reversed so no ball jams at the stop
    //  2. drive into the corner at TIP_CORNER_SPEED with the intake running
    //  3. sit in the corner TIP_CORNER_WAIT_SEC (intake still running), turret swings to the
    //     dpad RIGHT angle (back side of the RIGHT BUMPER preset) and the flywheel spins up
    //  4. shoot again from the corner, then drive the rest of the legs to park
    private Command tipRoutine() {
        Pose corner = new Pose(sidePose(legs[0].x, legs[0].y).x(), sidePose(legs[0].x, legs[0].y).y(),
                legEndHeading(legs[0], startPose, sidePose(legs[0].x, legs[0].y)));
        Leg[] toPark = java.util.Arrays.copyOfRange(legs, 1, legs.length);
        return sequential(
                // ---- 1. first volley, turret 90° right ----
                instant(() -> {
                    shooter.applyPreset(AutoShots.STRAIGHT_PRESET_ROW);
                    shooter.setTurretTargetDeg(AutoShots.TIP_FIRST_TURRET_DEG);
                }),
                shooter.spinUp(),
                shootVolley(),

                backOffStop(),

                // ---- 2. into the corner, slow, intaking ----
                instant(() -> {
                    status = "driving into the corner (intaking)";
                    intaking = true;
                    Constants.foresightConfig.maxPathSpeed.set(AutoShots.TIP_CORNER_SPEED);
                }),
                driveUpTo(startPose, legs[0], corner.heading(), AutoShots.TIP_CORNER_MAX_SEC),
                instant(org.firstinspires.ftc.teamcode.pedro.PathBraking::apply),   // normal speed again

                // ---- 3. sit + collect, aim for the corner shot ----
                instant(() -> {
                    status = "in the corner — collecting";
                    shooter.applyPresetBackSide(1);   // same as gamepad 2 dpad RIGHT
                }),
                shooter.spinUp(),
                waitMs(AutoShots.TIP_CORNER_WAIT_SEC * 1000),
                instant(() -> intaking = false),

                // ---- 4. second volley (fires longer: more balls), then park ----
                shootVolley(AutoShots.TIP_CORNER_FIRE_SEC),
                instant(() -> status = "driving to park"),
                parkDrive(corner, toPark),
                instant(() -> status = "PARKED")
        );
    }

    // 8 BALL FLOWER (all numbers in AutoShots → FLOWER_...):
    //  1. Straight preset (dpad UP, turret forward) → shoot → back balls off the stop
    //  2. drive forward, then over to the flower (normal speed, rounded corner)
    //  3. turn to face the flower, THEN ramp DOWN, intake on, drive INTO the flower very slowly, sit FLOWER_SIT_SEC
    //     while wiggling left / right FLOWER_WIGGLE_DEG
    //  4. back out slowly, intake off, ramp UP
    //  5. into the corner (RIGHT BUMPER preset aims + spins up on the way) → shoot → park
    private Command flowerRoutine() {
        Pose[] at = legEnds();
        // in front of the flower, already turned to face it
        Pose facingFlower = new Pose(at[1].x(), at[1].y(), legStartHeading(legs[2], at[1], at[2]));
        return sequential(
                // ---- 1. first volley ----
                instant(() -> shooter.applyPreset(AutoShots.STRAIGHT_PRESET_ROW)),
                shooter.spinUp(),
                shootVolley(),
                backOffStop(),

                // ---- 2. forward, then over to the flower ----
                instant(() -> status = "driving to the flower"),
                parkDrive(startPose, new Leg[]{ legs[0], legs[1] }),

                // ---- 3. turn to face the flower, THEN ramp down, creep in with the intake on, sit ----
                turnInPlace(facingFlower, "turning to the flower"),
                instant(() -> { status = "ramp DOWN"; ramp.down(); }),
                waitMs(AutoShots.FLOWER_RAMP_MOVE_SEC * 1000),
                instant(() -> {
                    status = "into the flower (intaking)";
                    intaking = true;
                    Constants.foresightConfig.maxPathSpeed.set(AutoShots.FLOWER_IN_SPEED);
                }),
                driveUpTo(facingFlower, legs[2], at[2].heading(), AutoShots.FLOWER_IN_MAX_SEC),
                instant(() -> status = "in the flower — collecting"),
                wiggle(at[2].heading(), AutoShots.FLOWER_SIT_SEC),

                // ---- 4. back out slowly, then intake off + ramp up ----
                instant(() -> {
                    status = "backing out of the flower";
                    Constants.foresightConfig.maxPathSpeed.set(AutoShots.FLOWER_BACK_SPEED);
                }),
                parkDrive(at[2], new Leg[]{ legs[3] }),
                instant(() -> {
                    org.firstinspires.ftc.teamcode.pedro.PathBraking.apply();   // normal speed again
                    intaking = false;
                    intake.setPower(0);
                    transfer.stop();
                    ramp.up();
                }),

                // ---- 5. into the corner, shoot (RIGHT BUMPER preset), park ----
                instant(() -> {
                    status = "driving to the corner";
                    shooter.applyPreset(AutoShots.CLOSE_PRESET_ROW);   // RIGHT BUMPER, same as the Close autos
                }),
                shooter.spinUp(),
                parkDrive(at[3], new Leg[]{ legs[4] }),
                shootVolley(AutoShots.TIP_CORNER_FIRE_SEC),
                instant(() -> status = "driving to park"),
                parkDrive(at[4], java.util.Arrays.copyOfRange(legs, 5, legs.length)),
                instant(() -> status = "PARKED")
        );
    }

    // Drives a leg that ends AGAINST something (flower, wall). Pedro only calls a path done when the
    // robot reaches the point, so if it gets blocked first it would wait forever and the auto would
    // be stuck. This goes on after maxSec no matter what, and holds wherever the robot really is.
    private Command driveUpTo(Pose start, Leg leg, double endHeading, double maxSec) {
        return sequential(
                parkDrive(start, new Leg[]{ leg }).raceWith(waitMs(maxSec * 1000)),
                instant(() -> follower.hold(
                        new Pose(follower.pose().x(), follower.pose().y(), endHeading))));
    }

    // holds the spot it's at for `sec` seconds while turning left / right by FLOWER_WIGGLE_DEG to shake balls
    // loose. The last swing goes back to straight so the robot backs out straight.
    private Command wiggle(double straight, double sec) {
        double deg = AutoShots.FLOWER_WIGGLE_DEG, swingSec = AutoShots.FLOWER_WIGGLE_SEC;
        if (deg == 0 || swingSec <= 0 || sec < 2 * swingSec) return waitMs(sec * 1000);
        int swings = (int) Math.round(sec / swingSec);
        Command[] steps = new Command[swings];
        for (int i = 0; i < swings; i++) {
            double offset = i == swings - 1 ? 0 : i % 2 == 0 ? deg : -deg;   // + = left
            double heading = straight + Math.toRadians(offset);
            boolean first = i == 0;
            steps[i] = sequential(
                    instant(() -> {
                        if (first) wiggleSpot = follower.pose();   // where it really stopped
                        follower.hold(new Pose(wiggleSpot.x(), wiggleSpot.y(), heading));
                    }),
                    waitMs(sec * 1000 / swings));
        }
        return sequential(steps);
    }

    // where each leg ENDS (this alliance), with the heading the robot has there
    private Pose[] legEnds() {
        Pose[] out = new Pose[legs.length];
        Pose from = startPose;
        for (int i = 0; i < legs.length; i++) {
            Pose to = sidePose(legs[i].x, legs[i].y);
            out[i] = new Pose(to.x(), to.y(), legEndHeading(legs[i], from, to));
            from = to;
        }
        return out;
    }

    // after a shot, before intaking: stop OPEN + transfer REVERSE briefly so no ball jams at the stop
    private Command backOffStop() {
        return sequential(
                instant(() -> status = "backing balls off the stop"),
                transfer.openStopCommand(),
                instant(transfer::unjam),
                waitMs(AutoShots.TIP_BACKOUT_SEC * 1000),
                transfer.stopCommand(),
                transfer.closeStopCommand());
    }

    // wait for the flywheel, settle, then OPEN → FIRE → UNJAM (reverse) → CLEAR → close
    private Command shootVolley() { return shootVolley(AutoShots.FIRE_SEC); }

    private Command shootVolley(double fireSec) {
        return sequential(
                instant(() -> status = "spinning up"),
                shooter.waitForSpeed().raceWith(waitMs(AutoShots.SPIN_UP_TIMEOUT_MS)),
                waitMs(AutoShots.SETTLE_SEC * 1000),

                instant(() -> status = "SHOOTING"),
                transfer.openStopCommand(),
                waitMs(Transfer.STOP_OPEN_SEC * 1000),
                intake.feed(),
                transfer.feedCommand(),
                waitMs(fireSec * 1000),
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
                shooter.stop());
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
    private BallSensor ballSensor;
    private Pose wiggleSpot;            // 8 Ball Flower: where the robot sits while wiggling
    private Ramp ramp;
    private boolean intaking = false;   // 8 Ball Tip: intake on, transfer stages balls up to the sensor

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
        if (legPast == null || legPast.length != count) {   // new set of legs (8 Ball Tip has two)
            measLeg = -1;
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
            telemetry.addLine(String.format(Locale.US, "%s:  max past %+.1f   settled %+.1f   top speed %.0f in/s",
                    legPast.length == 1 ? "Park" : "Leg " + (i + 1), Math.max(0, legPast[i]), settled, legTopSpeed[i]));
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
        ballSensor = new BallSensor(hardwareMap);
        ramp = new Ramp(hardwareMap);   // ramp UP (servos stay powered); only the Flower auto folds it down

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
        if (intaking) {                                  // same as TeleOp intaking
            intake.setPower(Intake.FEED_POWER);
            if (ballSensor.hasBall()) transfer.stop(); else transfer.load();
        }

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
