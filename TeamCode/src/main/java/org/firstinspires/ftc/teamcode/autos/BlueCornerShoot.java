package org.firstinspires.ftc.teamcode.autos;

import static org.firstinspires.ftc.teamcode.pedro.FieldConstants.redToBlue;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * ╔══════════════════════════════════════════════════════════════════════════════════════════════╗
 * ║  BLUE CORNER SHOOT — shoot from the corner (turret left), then drive to park                 ║
 * ║  ➜ Nothing to edit here: it uses RedCornerShoot's poses, rotated 180° around the field.     ║
 * ╚══════════════════════════════════════════════════════════════════════════════════════════════╝
 *
 *  Blue starts in the corner DIAGONALLY OPPOSITE red's:  x → 144 − x,  y → 144 − y,  heading + 180°.
 *  Rotating keeps left as left: it drives out then turns LEFT, and the turret points LEFT.
 */
@Autonomous(name = "Blue Corner Shoot", group = "Blue")
public class BlueCornerShoot extends CornerShootBase {

    public BlueCornerShoot() {
        super(true,
                redToBlue(RedCornerShoot.START_POSE),
                redToBlue(RedCornerShoot.DRIVE_OUT),
                redToBlue(RedCornerShoot.DRIVE_UP),
                redToBlue(RedCornerShoot.PARK_POSE));
    }
}
