package org.firstinspires.ftc.teamcode.autos.blue;

import static org.firstinspires.ftc.teamcode.pedro.FieldConstants.redToBlue;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.autos.LeaveAndParkBase;
import org.firstinspires.ftc.teamcode.autos.red.RedLeaveAndPark;

/*
 * ╔══════════════════════════════════════════════════════════════════════════════════════════════╗
 * ║  BLUE LEAVE AND PARK                                                                         ║
 * ║  ➜ Nothing to edit here: uses RedLeaveAndPark's poses, rotated 180° around the field.       ║
 * ╚══════════════════════════════════════════════════════════════════════════════════════════════╝
 */
@Autonomous(name = "Blue - Leave + Park (pick start in INIT)", group = "Blue")
public class BlueLeaveAndPark extends LeaveAndParkBase {

    public BlueLeaveAndPark() {
        super(true,
                redToBlue(RedLeaveAndPark.LEFT_CLOSE_START),  rotate(RedLeaveAndPark.LEFT_CLOSE_WAYPOINT),
                redToBlue(RedLeaveAndPark.RIGHT_CLOSE_START), rotate(RedLeaveAndPark.RIGHT_CLOSE_WAYPOINT),
                redToBlue(RedLeaveAndPark.RIGHT_FAR_START),   rotate(RedLeaveAndPark.RIGHT_FAR_WAYPOINT),
                redToBlue(RedLeaveAndPark.PARK_LEFT), redToBlue(RedLeaveAndPark.PARK_RIGHT));
    }

    // waypoints can be null (= no waypoint)
    private static Pose rotate(Pose red) { return red == null ? null : redToBlue(red); }
}
