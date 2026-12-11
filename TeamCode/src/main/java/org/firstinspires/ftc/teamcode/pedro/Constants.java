package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("Front Left");
        c.frontRightName.set("Front Right");
        c.backLeftName.set("Back Left");
        c.backRightName.set("Back Right");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(true);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-5.79830709);
        c.yPodOffset.set(1.43818898);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // Foresight (path follower) — from AutoTune "Foresight Procedure" on the real robot (Dec 2026).
    // Re-run AutoTune and paste its Java output here if the robot's weight or drivetrain changes.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.2985491232682598);
                Controller secondaryTranslationalForward = Controller.proportional(0.11030592366812675);
                Controller primaryTranslationalLateral = Controller.proportional(0.5142171705920767);
                Controller secondaryTranslationalLateral = Controller.proportional(0.18998950439791845);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01388493098942786));
                c.brake.set(Controller.proportionalFeedforward(0.011802191341013681));

                c.headingFeedback.set(Controller.proportional(4.252820107347617));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04599814969519538, 0.010342438668580502));

                c.linearBrakeCoefficients.set(Matrix.diag(0.12631224084508624, 0.06195107441115363));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0011070317209954778, 0.0019236334941994616));

                c.maxAchievableForwardVelocity.set(74.4564697761693);
                c.maxAchievableStrafeVelocity.set(54.428151718103365);
                c.naturalForwardDeceleration.set(29.963786244110196);
                c.naturalStrafeDeceleration.set(71.55936849871931);
            }
    );

    public static Follower create(HardwareMap h) {
        // overshoot fixes from FTC Dashboard → "Path Braking" (see PathBraking.java)
        foresightConfig.brakeAggression.set(PathBraking.BRAKE_AGGRESSION);
        foresightConfig.maxPathSpeed.set(PathBraking.MAX_PATH_SPEED > 0     // fraction of max speed
                ? PathBraking.MAX_PATH_SPEED : ForesightConfig.Constraint.NONE);
        foresightConfig.maxBrakingPower.set(PathBraking.MAX_BRAKING_POWER);

        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
                );
        }
}