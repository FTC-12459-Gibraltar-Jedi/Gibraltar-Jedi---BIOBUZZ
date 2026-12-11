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

    // Foresight (path follower) — from AutoTune "Foresight Procedure" on the real robot, re-tuned 12/11/2026 with the ramp on.
    // Re-run AutoTune and paste its Java output here if the robot's weight or drivetrain changes.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.2895753355055964);
                Controller secondaryTranslationalForward = Controller.proportional(0.10699034887384781);
                Controller primaryTranslationalLateral = Controller.proportional(0.5618244135441413);
                Controller secondaryTranslationalLateral = Controller.proportional(0.2075791085797462);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01374033417094954));
                c.brake.set(Controller.proportionalFeedforward(0.011679284045307109));

                c.headingFeedback.set(Controller.proportional(5.4873967306633356));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.053867235916021404, 0.008274639120521872));

                c.linearBrakeCoefficients.set(Matrix.diag(0.09069027131478671, 0.038136355676060205));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0019549547894988375, 0.002711631324514007));

                c.maxAchievableForwardVelocity.set(73.96021759136818);
                c.maxAchievableStrafeVelocity.set(53.78660468494111);
                c.naturalForwardDeceleration.set(29.346969543801528);
                c.naturalStrafeDeceleration.set(78.0944976912807);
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