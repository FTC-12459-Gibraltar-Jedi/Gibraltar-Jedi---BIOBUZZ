package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

public class Tuning {
    // Tuners go here

    @Tuner
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    @Tuner
    public static Procedure tests() {
        // drivetrain + localizer + follower algorithm, so every test works (Odometry, Line, Hold, ...)
        return new Tests(
                hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig),
                hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                () -> {
                    PathBraking.apply();
                    return new com.pedropathing.algorithm.Foresight(Constants.foresightConfig);
                });
    }

    @Tuner
    public static Procedure pinpointTuner() {
        // drivetrain lets it find the pod offsets automatically by spinning the robot in place
        return new PinpointTuner(hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig));
    }

    // Foresight (the path follower): AutoTune at http://192.168.43.1:10158 → "Foresight Procedure".
    // When done, copy the Java tab's ForesightConfig into Constants.foresightConfig.
    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner(
                hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig));
    }


}
