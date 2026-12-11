package org.firstinspires.ftc.teamcode.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.FieldConstants;
import org.firstinspires.ftc.teamcode.pedro.ShooterConstants;
import org.firstinspires.ftc.teamcode.subsystems.AllianceLight;
import org.firstinspires.ftc.teamcode.subsystems.BallSensor;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.PresetStorage;
import org.firstinspires.ftc.teamcode.subsystems.Ramp;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

import java.util.Locale;

/*
 * ╔══════════════════════════════════════════════════════════════════════════════════════════════╗
 * ║  JEDI TELEOP                                                                                 ║
 * ╚══════════════════════════════════════════════════════════════════════════════════════════════╝
 *
 *  INIT (either gamepad)
 *  ─────────────────────
 *   X / B ............ Blue / Red alliance (already set if an auto ran)
 *   Turret ........... Point it FORWARD before INIT: its position at INIT becomes 0°
 *                      (skipped right after an auto, which zeroes it itself)
 *   Gamepad 2 LB+RB+Y  Erase saved presets → back to the values in ShooterConstants
 *
 *  GAMEPAD 1 — DRIVER
 *  ──────────────────
 *   Left stick ....... Drive (field-centric: forward = away from your drivers)
 *   Right stick X .... Turn
 *   Left bumper ...... Hold for SLOW mode, 50% (normal is full speed)
 *   Y ................ Reset heading (point robot away from drivers first)
 *   Dpad left ........ Relocalize: robot is in OUR LEFT corner
 *   Dpad right ....... Relocalize: robot is in OUR RIGHT corner
 *   (no shooter / turret controls on gamepad 1)
 *   Right trigger .... Intake (pull harder = faster). The transfer pulls balls up until the
 *                      ball sensor sees one, then stops and waits for the shot.
 *   Left trigger ..... Outtake / spit out — overrides everything else on the intake
 *   (automatic) ...... Driving BACKWARDS runs the intake in so balls aren't dragged out
 *   A ................ Flower ramp DOWN / UP (toggle)
 *   B ................ Flower ramp MID (0.2) / UP (toggle)
 *
 *  GAMEPAD 2 — OPERATOR
 *  ────────────────────
 *   Left trigger ..... Hold for AUTO AIM (turret, hood, and RPM follow the robot; flywheel spins)
 *   Right stick X .... Manual turret (left / right)
 *   Left stick Y ..... Manual hood (up / down)
 *   Stick clicks ..... Right stick click +RPM, left stick click -RPM
 *   Presets (turret + hood + RPM):
 *     Dpad down / up . close / far (turret forward)
 *     Left bumper .... turret LEFT (+44°)      Right bumper ... turret RIGHT (-44°)
 *     Dpad left ...... LB shot on the BACK of the left side (+136°), same hood + RPM as LB
 *     Dpad right ..... RB shot on the BACK of the right side (-136°), same hood + RPM as RB
 *   Y + dpad down/up or Y + bumper ... SAVE what you're aiming at now into that preset (until
 *                      reboot — copy the PRESET line from telemetry into ShooterConstants to keep it).
 *                      Dpad left/right aren't saved: they always follow their bumper preset.
 *   X ................ Turret forward reset (point turret STRAIGHT FORWARD first)
 *   Back ............. Hood load mode on/off (hood swap; flywheel forced off)
 *   A (hold) ......... Manual transfer FORWARD (toward the shooter) — ball stop opens too
 *   B (hold) ......... Manual transfer REVERSE — ball stop opens too
 *   Right trigger .... SHOOT: spins the flywheel; once it's at speed runs the shot sequence:
 *                      ball stop opens → fire 2 s → quick reverse → fire again (clears the
 *                      last ball) → stop closes. The ball stop is closed at all other times.
 *                      Release and pull again to shoot again. Turret yaw LOCKED while shooting.
 *
 *  Files to edit:  ShooterConstants (shooter numbers)   FieldConstants (field positions)
 *  Live tuning:    FTC Dashboard → http://192.168.43.1:8080/dash  ("Shooter" and "TeleOp" groups)
 */
@Config("TeleOp")
@TeleOp
public class Jedi_Tele extends OpMode {

    //==[SETTINGS — live-editable in FTC Dashboard]=================================================

    public static double SLOW_SPEED = 0.5;                 // drive speed while left bumper is held
    public static double RPM_STEP = 50;                    // RPM per bumper press (gamepad 2)
    public static double YAW_STICK_SPEED = 2.0;            // manual turret speed (degrees per loop)
    public static double PITCH_STICK_SPEED = 0.005;        // manual hood speed (make negative to flip)
    public static double BACKWARD_INTAKE_STICK = 0.1;      // how hard you drive backwards before the intake auto-runs
    public static double BACKWARD_INTAKE_POWER = 1.0;      // intake power while driving backwards
    public static double STICK_DEADZONE = 0.08;            // stick values smaller than this count as 0
    private static final double TRIGGER_THRESHOLD = 0.1;   // how far a trigger must be pulled to count


    //==[HARDWARE]==================================================================================

    private Follower follower;           // Pedro Pathing: drivetrain + odometry
    private Shooter shooter;             // flywheel, turret, hood
    private Intake intake;               // intake motor (direction setting is in subsystems/Intake)
    private Transfer transfer;           // moves balls from the intake into the shooter
    private BallSensor ballSensor;       // sees a ball staged right before the shooter
    private GoBildaPrismDriver prism;    // LEDs (null if "prism" isn't in the robot configuration)
    private AllianceLight allianceLight; // goBILDA RGB light: blue / red for our alliance
    private Ramp ramp;                   // flower ramp (two servos, "flower left" / "flower right")


    //==[STATE]=====================================================================================

    private boolean blueAlliance = OpModeStorage.blueAlliance;  // set by whichever auto ran last

    // filled in each loop, shown on telemetry
    private boolean autoAim = false;
    private boolean flywheelOn = false;
    private boolean shooting = false;            // a shot sequence is running (RT held, flywheel was at speed)
    private ShotPhase shotPhase = ShotPhase.IDLE;
    private final ElapsedTime shotTimer = new ElapsedTime();
    private boolean drivingBackwards = false;
    private double driveForwardCommand = 0;      // robot-relative forward drive power this loop (- = backwards)
    private String transferMode = "off";
    private double goalDistance = 0;
    private String presetStatus = "none loaded";


    // =============================================================================================
    //  OPMODE LIFECYCLE   (init → init_loop → start → loop … → stop)
    // =============================================================================================

    @Override
    public void init() {
        // also show telemetry on FTC Dashboard if it's running (does nothing if it isn't)
        FtcDashboard dashboard = FtcDashboard.getInstance();
        if (dashboard != null) {
            telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());
        }

        follower = Constants.create(hardwareMap);
        shooter = new Shooter(hardwareMap);
        PresetStorage.loadOnce();   // presets saved with Y + dpad, if any

        // turret: wherever it is at INIT becomes 0° (forward) — unless an auto just ran, because
        // auto already zeroed it facing forward and then aimed it somewhere else
        if (OpModeStorage.turretZeroedByAuto) {
            OpModeStorage.turretZeroedByAuto = false;
        } else {
            shooter.zeroTurret();
        }

        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        ballSensor = new BallSensor(hardwareMap);
        ramp = new Ramp(hardwareMap);   // goes UP at INIT

        // tryGet: run without LEDs instead of crashing if the Prism isn't configured
        prism = hardwareMap.tryGet(GoBildaPrismDriver.class, "prism");
        allianceLight = new AllianceLight(hardwareMap);
        lightsOn();
    }

    @Override
    public void init_loop() {
        // only needed if no auto ran — otherwise the auto already picked the alliance
        if (gamepad1.x || gamepad2.x) blueAlliance = true;
        if (gamepad1.b || gamepad2.b) blueAlliance = false;
        allianceLight.show(blueAlliance);   // stays this color for the whole match

        // gamepad 2 LB + RB + Y: erase saved presets, go back to the values written in the code
        if (gamepad2.left_bumper && gamepad2.right_bumper && gamepad2.y) PresetStorage.clear();

        telemetry.addLine("════════ JEDI TELEOP ════════");
        telemetry.addData("Alliance (X = blue, B = red)", blueAlliance ? "BLUE" : "RED");
        telemetry.addData("Start Pose", OpModeStorage.autonomousEndPose != null ? "FROM AUTO" : "DEFAULT");
        telemetry.addData("Prism LEDs", prism != null ? "CONNECTED" : "NOT CONFIGURED (\"prism\")");
        telemetry.addData("RGB light", allianceLight.isConnected() ? "CONNECTED" : "NOT CONFIGURED (\"RGB light\")");
        telemetry.addData("Presets", PresetStorage.isUsingFile()
                ? "SAVED on robot (gamepad 2 LB+RB+Y = erase)"
                : "from code (ShooterConstants)");
    }

    @Override
    public void start() {
        gamepad1.bWasPressed();   // forget B presses from INIT (B = red there), so the ramp doesn't move at start
        if (OpModeStorage.autonomousEndPose != null) {
            // pick up exactly where auto left off, then forget it so a later TeleOp doesn't reuse it
            follower.setPose(OpModeStorage.autonomousEndPose);
            OpModeStorage.autonomousEndPose = null;
        } else {
            follower.setPose(FieldConstants.startPose(blueAlliance));
        }
        follower.update();
    }

    @Override
    public void loop() {
        updateDrive();

        Pose robotPose = follower.pose();
        updateTurretAndHood(robotPose);
        updateFlywheel();
        updateBallHandling();
        updateRamp();

        updateTelemetry(robotPose);
    }

    @Override
    public void stop() {
        lightsOff();
        allianceLight.off();
    }


    // =============================================================================================
    //  DRIVE   (gamepad 1)
    // =============================================================================================

    private void updateDrive() {
        double heading = follower.pose().heading();
        double driverHeading = FieldConstants.driverHeadingRadians(blueAlliance);

        // ---- Y: reset heading (robot must be pointed straight away from the drivers) ----
        if (gamepad1.yWasPressed()) {
            Pose current = follower.pose();
            follower.setHeading(driverHeading);
            heading = driverHeading;
            moveHoldTarget(new Pose(current.x(), current.y(), driverHeading));
        }

        // ---- dpad left/right: relocalize in one of our corners ----
        Pose corner = null;
        if (gamepad1.dpadLeftWasPressed())  corner = FieldConstants.leftCorner(blueAlliance);
        if (gamepad1.dpadRightWasPressed()) corner = FieldConstants.rightCorner(blueAlliance);
        if (corner != null) {
            follower.setPose(corner);
            heading = corner.heading();
            moveHoldTarget(corner);
        }

        // ---- sticks: field-centric drive, full speed unless left bumper is held (then 50%) ----
        double speed = gamepad1.left_bumper ? SLOW_SPEED : 1.0;

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y * speed,
                -gamepad1.left_stick_x * speed,
                -gamepad1.right_stick_x * speed,
                heading,
                -driverHeading          // stick forward = away from our drivers
        );

        // holds position automatically when the sticks are released
        // (low input threshold because inputs are scaled down at 50% speed)
        ManualDrive.driveOrHold(follower, powers, 0.05, 0.2);

        // fieldCentric already turned the sticks into ROBOT-relative powers, so this is
        // "how hard is the robot being driven toward its own back" (used for auto-intake)
        driveForwardCommand = powers.forward();
        follower.update();
    }

    // After changing the robot's position, auto hold's target must move too — otherwise the robot
    // drives/turns back to the old target, which is in the old coordinates.
    private void moveHoldTarget(Pose pose) {
        if (follower.holding()) {
            follower.hold(pose);
        }
    }


    // =============================================================================================
    //  TURRET + HOOD   (gamepad 2)
    // =============================================================================================

    private void updateTurretAndHood(Pose robotPose) {
        // ---- back: hood load mode ----
        if (gamepad2.backWasPressed()) shooter.toggleLoading();

        // ---- X: turret forward reset (turret must be pointed straight forward) ----
        if (gamepad2.xWasPressed()) shooter.zeroTurret();

        // ---- which goal: our color, on whichever half of the field we're on ----
        Pose goal = shooter.goalFor(robotPose, blueAlliance);
        goalDistance = Shooter.distanceToGoal(robotPose, goal);
        autoAim = gamepad2.left_trigger > TRIGGER_THRESHOLD;

        // ---- presets: dpad down/up + bumpers load one — or, while Y is held, SAVE the current aim ----
        int row = -1;
        if (gamepad2.dpadDownWasPressed())    row = 0;   // close
        if (gamepad2.rightBumperWasPressed()) row = 1;   // turret RIGHT
        if (gamepad2.dpadUpWasPressed())      row = 2;   // far
        if (gamepad2.leftBumperWasPressed())  row = 3;   // turret LEFT
        // dpad left/right: the LB / RB shot with the turret swung to the BACK of the same side
        // (180 - angle: 44° → 136°), same hood + RPM. Not saved with Y: they follow the bumper presets.
        if (gamepad2.dpadLeftWasPressed()) {
            shooter.applyPresetBackSide(3);
            presetStatus = "loaded DPAD LEFT (LB shot, back side)";
        }
        if (gamepad2.dpadRightWasPressed()) {
            shooter.applyPresetBackSide(1);
            presetStatus = "loaded DPAD RIGHT (RB shot, back side)";
        }
        if (row >= 0) {
            if (gamepad2.y) {
                shooter.savePreset(row);
                presetStatus = "SAVED " + PRESET_NAMES[row] + " (copy into ShooterConstants to keep)";
            } else {
                shooter.applyPreset(row);
                presetStatus = "loaded " + PRESET_NAMES[row];
            }
        }

        // ---- aiming ----
        if (shooter.isLoading()) {
            // hood is parked for a swap: ignore aiming until back is pressed again
        } else if (autoAim) {
            shooter.aimAt(robotPose, goal);
        } else {
            // deadzone: a stick resting slightly off-center would otherwise creep the turret/hood
            shooter.adjustYaw(-deadzone(gamepad2.right_stick_x) * YAW_STICK_SPEED);   // right stick: turret
            shooter.adjustPitch(-deadzone(gamepad2.left_stick_y) * PITCH_STICK_SPEED); // left stick: hood
            if (gamepad2.rightStickButtonWasPressed()) shooter.adjustRpm(RPM_STEP);    // click right stick: +RPM
            if (gamepad2.leftStickButtonWasPressed())  shooter.adjustRpm(-RPM_STEP);   // click left stick: -RPM
        }
    }


    // =============================================================================================
    //  FLYWHEEL   (gamepad 2 only: right trigger = shoot, left trigger = auto aim)
    // =============================================================================================

    private void updateFlywheel() {
        flywheelOn = autoAim
                || gamepad2.right_trigger > TRIGGER_THRESHOLD;

        shooter.setRunning(flywheelOn);
        shooter.update();
    }


    // =============================================================================================
    //  BALL HANDLING — intake + transfer + ball sensor
    // =============================================================================================
    //   SHOOTING (gamepad 2 RT held + flywheel at speed) → timed shot sequence (see below)
    //   MANUAL   (gamepad 2 A / B held)                   → transfer forward / reverse (overrides
    //                                                        the automatic transfer)
    //   OUTTAKE  (gamepad 1 LT)                           → intake runs out, transfer stops
    //   INTAKING (gamepad 1 RT, or driving backwards)     → intake runs in; transfer pulls balls up
    //                                                        (same direction as the intake) until the
    //                                                        ball sensor sees one, then stops
    //   otherwise                                         → both stopped
    //
    //   SHOT SEQUENCE (times in subsystems/Transfer):
    //     FIRE    FIRE_SEC           transfer forward + intake in
    //     (OPEN   STOP_OPEN_SEC      ball stop swings open, transfer waits — before FIRE)
    //     UNJAM   UNJAM_REVERSE_SEC  transfer quick reverse, intake stopped  (frees the last ball)
    //     CLEAR   CLEAR_SEC          transfer forward + intake in            (launches it)
    //     DONE    until RT released  transfer stopped
    //   Letting go of RT stops it; pulling RT again starts a fresh sequence.

    private enum ShotPhase { IDLE, OPEN, FIRE, UNJAM, CLEAR, DONE }

    private void updateShotSequence() {
        boolean shootHeld = gamepad2.right_trigger > TRIGGER_THRESHOLD;
        double t = shotTimer.seconds();

        if (!shootHeld) {
            shotPhase = ShotPhase.IDLE;
        } else if (shotPhase == ShotPhase.IDLE && shooter.atSpeed()) {
            shotPhase = ShotPhase.OPEN;
            shotTimer.reset();
        } else if (shotPhase == ShotPhase.OPEN && t > Transfer.STOP_OPEN_SEC) {
            shotPhase = ShotPhase.FIRE;
            shotTimer.reset();
        } else if (shotPhase == ShotPhase.FIRE && t > Transfer.FIRE_SEC) {
            shotPhase = ShotPhase.UNJAM;
            shotTimer.reset();
        } else if (shotPhase == ShotPhase.UNJAM && t > Transfer.UNJAM_REVERSE_SEC) {
            shotPhase = ShotPhase.CLEAR;
            shotTimer.reset();
        } else if (shotPhase == ShotPhase.CLEAR && t > Transfer.CLEAR_SEC) {
            shotPhase = ShotPhase.DONE;
        }

        shooting = shotPhase != ShotPhase.IDLE;

        // ball stop: open while the shot sequence is running OR manual transfer (GP2 A / B) is held
        if (shotPhase == ShotPhase.OPEN || shotPhase == ShotPhase.FIRE
                || shotPhase == ShotPhase.UNJAM || shotPhase == ShotPhase.CLEAR
                || gamepad2.a || gamepad2.b) {
            transfer.openStop();
        } else {
            transfer.closeStop();
        }
    }

    private void updateBallHandling() {
        updateShotSequence();

        // turret yaw is locked from the first shot until RT is released, so nothing re-aims it
        shooter.setYawLocked(shooting);

        // ---- intake power ----
        double intakeIn = gamepad1.right_trigger;
        double outtake = gamepad1.left_trigger;
        drivingBackwards = driveForwardCommand < -BACKWARD_INTAKE_STICK;  // driving toward the robot's back
        if (drivingBackwards) intakeIn = Math.max(intakeIn, BACKWARD_INTAKE_POWER);

        double intakePower;
        if (outtake > TRIGGER_THRESHOLD) {
            intakePower = -outtake;                            // outtake overrides everything
        } else if (shotPhase == ShotPhase.FIRE || shotPhase == ShotPhase.CLEAR) {
            intakePower = Intake.FEED_POWER;                   // push balls up behind the transfer
        } else if (shotPhase == ShotPhase.UNJAM) {
            intakePower = 0;                                   // don't fight the transfer's reverse
        } else {
            intakePower = intakeIn;
        }
        intake.setPower(intakePower);

        // ---- transfer ----
        boolean intaking = intakePower > TRIGGER_THRESHOLD;
        if (gamepad2.a) {
            transferMode = "MANUAL forward";
            transfer.feed();
        } else if (gamepad2.b) {
            transferMode = "MANUAL reverse";
            transfer.reverse();
        } else if (shotPhase == ShotPhase.FIRE || shotPhase == ShotPhase.CLEAR) {
            transferMode = shotPhase.name();
            transfer.feed();
        } else if (shotPhase == ShotPhase.OPEN) {
            transferMode = "opening ball stop";
            transfer.stop();
        } else if (shotPhase == ShotPhase.UNJAM) {
            transferMode = "UNJAM (reverse)";
            transfer.unjam();
        } else if (shotPhase == ShotPhase.DONE) {
            transferMode = "shot done — release RT";
            transfer.stop();
        } else if (intaking && !ballSensor.hasBall()) {
            transferMode = "loading";
            transfer.load();
        } else if (intaking) {
            // a ball is staged: transfer stops (brakes) while the intake keeps pulling balls in
            transferMode = "ball ready (transfer stopped)";
            transfer.stop();
        } else {
            transferMode = ballSensor.hasBall() ? "ball ready" : "off";
            transfer.stop();
        }
    }


    // =============================================================================================
    //  FLOWER RAMP   (gamepad 1 A = down, B = mid)
    // =============================================================================================

    private void updateRamp() {
        if (gamepad1.aWasPressed()) ramp.toggleDown();   // A: all the way down / back up
        if (gamepad1.bWasPressed()) ramp.toggleMid();    // B: midpoint / back up
        ramp.apply();   // so Dashboard changes to Ramp UP / DOWN show right away
    }


    // =============================================================================================
    //  LIGHTS   (goBILDA Prism)
    // =============================================================================================

    // shows Artboard 0 (made with the "Prism Configurator" OpMode)
    private void lightsOn() {
        if (prism != null) prism.loadAnimationsFromArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_0);
    }

    // turns the LEDs off to save battery; saved artboards are kept on the Prism
    private void lightsOff() {
        if (prism != null) prism.clearAllAnimations();
    }


    // =============================================================================================
    //  TELEMETRY
    // =============================================================================================

    private void updateTelemetry(Pose robotPose) {
        String alliance = blueAlliance ? "BLUE" : "RED";

        if (shooter.getTurretFault() != null) {
            telemetry.addLine("⛔ TURRET SHUT OFF: " + shooter.getTurretFault());
            telemetry.addLine("   Fix it, point the turret forward, then press gamepad 2 X");
            telemetry.addLine();
        }
        if (shooter.isLoading()) {
            telemetry.addLine("⚠ HOOD LOADING — press BACK to exit");
            telemetry.addLine();
        }

        telemetry.addLine("──────── ROBOT ────────");
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Position", String.format(Locale.US, "x %.1f   y %.1f   heading %.0f°",
                robotPose.x(), robotPose.y(), Math.toDegrees(robotPose.heading())));
        telemetry.addData("Drive Speed", gamepad1.left_bumper ? "50% (slow)" : "FULL");
        telemetry.addData("Intake", String.format(Locale.US, "%.2f  (+ in / - out)%s",
                intake.getPower(), drivingBackwards ? "   AUTO: driving backwards" : ""));

        telemetry.addLine("──────── AIM ────────");
        telemetry.addData("Auto Aim", autoAim ? "ON" : "off");
        telemetry.addData("Aiming At", alliance + (shooter.isOnFarHalf() ? " FAR" : " CLOSE") + " goal");
        telemetry.addData("Goal Distance", String.format(Locale.US, "%.1f in", goalDistance));
        telemetry.addData("Turret", String.format(Locale.US, "%.1f° / %.1f° target   (power %.2f)",
                shooter.getTurretAngleDeg(), shooter.getTurretTargetDeg(), shooter.getTurretPower()));
        telemetry.addData("Turret encoder", shooter.getTurretTicks() + " ticks");
        telemetry.addData("Hood (pitch)", String.format(Locale.US, "%.3f", shooter.getPitch()));

        telemetry.addLine("──────── FLYWHEEL ────────");
        telemetry.addData("Running", flywheelOn && !shooter.isLoading() ? "YES" : "no");
        telemetry.addData("RPM", String.format(Locale.US, "%.0f / %.0f target",
                shooter.getCurrentRpm(), shooter.getTargetRpm()));
        telemetry.addData("Ready to Shoot", shooter.atSpeed() ? "YES" : "no");
        telemetry.addData("Transfer", transferMode + (shooting ? "   (turret yaw LOCKED)" : ""));
        telemetry.addData("Flower ramp (GP1 A down / B mid)", ramp.status());
        telemetry.addData("Ball Sensor", !ballSensor.isConnected() ? "NOT CONFIGURED (\"ballSensor\")"
                : ballSensor.hasBall() ? "BALL" : "empty");
        telemetry.addData("Motor Power", String.format(Locale.US, "%.2f", shooter.getPower()));

        telemetry.addLine("──────── TUNING ────────");
        telemetry.addData("Preset", presetStatus);
        // copy these straight into ShooterConstants once a shot scores from here
        telemetry.addLine(String.format(Locale.US, "PRESET row:     { %.1f, %.3f, %.0f },",
                shooter.getTurretTargetDeg(), shooter.getPitch(), shooter.getTargetRpm()));
        telemetry.addLine(String.format(Locale.US, "SHOT_TABLE row: { %.1f, %.3f, %.0f },",
                goalDistance, shooter.getPitch(), shooter.getTargetRpm()));
        for (int i = 0; i < PRESET_NAMES.length; i++) {
            double[] p = ShooterConstants.PRESETS[i];
            telemetry.addLine(String.format(Locale.US, "  %-6s { %.1f, %.3f, %.0f }",
                    PRESET_NAMES[i], p[0], p[1], p[2]));
        }
    }

    private static final String[] PRESET_NAMES = { "DPAD DOWN", "RB (right)", "DPAD UP", "LB (left)" };

    private static double deadzone(double stick) {
        return Math.abs(stick) < STICK_DEADZONE ? 0 : stick;
    }
}
