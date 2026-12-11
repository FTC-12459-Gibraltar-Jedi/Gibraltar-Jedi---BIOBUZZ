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
        c.xPodOffset.set(1.057004355656914);
        c.yPodOffset.set(-6.735713150999178);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // Foresight (path follower) — AutoTune "Foresight Procedure", re-tuned 12/11/2026 with Pedro 3.0.2
    // Re-run AutoTune and paste its Java output here if the robot's weight or drivetrain changes.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3233101298239301);
                Controller secondaryTranslationalForward = Controller.proportional(0.11945445396416644);
                Controller primaryTranslationalLateral = Controller.proportional(0.7981096704516464);
                Controller secondaryTranslationalLateral = Controller.proportional(0.29488019734872445);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01464751093881818));
                c.brake.set(Controller.proportionalFeedforward(0.012450384297995453));

                c.headingFeedback.set(Controller.proportional(2.2876103015826126));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05215629489750074, 0.009544119663675353));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10750250230673232, 0.05281412540346094));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0018145534305340685, 0.0024641182986165047));

                c.maxAchievableForwardVelocity.set(70.2356161543578);
                c.maxAchievableStrafeVelocity.set(50.06790616489165);
                c.naturalForwardDeceleration.set(30.48497038135664);
                c.naturalStrafeDeceleration.set(76.28459064147732);
            }
    );

    public static Follower create(HardwareMap h) {
        // overshoot fixes from FTC Dashboard → "Path Braking" (see PathBraking.java)
        PathBraking.apply();

        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
                );
        }
}