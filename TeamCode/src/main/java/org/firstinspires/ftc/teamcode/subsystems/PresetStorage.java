package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.pedro.ShooterConstants;

import java.io.File;
import java.util.Locale;

/*
 * ╔══════════════════════════════════════════════════════════════════════════════════════════════╗
 * ║  PRESET STORAGE                                                                              ║
 * ║  Saves the gamepad 2 dpad presets to a file on the Control Hub so they survive reboots.      ║
 * ╚══════════════════════════════════════════════════════════════════════════════════════════════╝
 *
 *  • Y + dpad in TeleOp saves a preset → the whole PRESETS table is written to the file.
 *  • LOAD_SAVED_FILE = false (current setting): the file is NOT loaded, so the values written in
 *    ShooterConstants.PRESETS are always used. Y + dpad saves still work until the robot reboots.
 *  • LOAD_SAVED_FILE = true: TeleOp INIT loads the file, and it WINS over ShooterConstants — even
 *    after you deploy new code. Clear it during TeleOp INIT with gamepad 2 LB + RB + Y.
 *
 *  File:  /sdcard/FIRST/settings/jedi_presets.txt   (one line per preset: turret, pitch, rpm)
 */
public class PresetStorage {

    // false = ShooterConstants.PRESETS always wins (tune by editing the code)
    public static final boolean LOAD_SAVED_FILE = false;

    private static final File FILE = AppUtil.getInstance().getSettingsFile("jedi_presets.txt");

    // copy of the presets exactly as written in ShooterConstants, for "reset to code values"
    private static final double[][] CODE_PRESETS = copy(ShooterConstants.PRESETS);

    private static boolean loaded = false;
    private static boolean usingFile = false;


    //==[LOAD]======================================================================================

    // Loads the saved presets into ShooterConstants.PRESETS. Only reads the file once per app start,
    // so live FTC Dashboard edits aren't overwritten every time an OpMode starts.
    public static void loadOnce() {
        if (loaded) return;
        loaded = true;
        if (!LOAD_SAVED_FILE || !FILE.exists()) return;

        try {
            String[] lines = ReadWriteFile.readFile(FILE).trim().split("\n");
            double[][] presets = ShooterConstants.PRESETS;

            // the file may have fewer rows than PRESETS (e.g. saved before a preset was added):
            // load the rows it has, and keep the code values for the rest
            int rows = Math.min(lines.length, presets.length);
            double[][] parsed = new double[rows][3];
            for (int i = 0; i < rows; i++) {
                String[] parts = lines[i].trim().split(",");
                for (int j = 0; j < 3; j++) parsed[i][j] = Double.parseDouble(parts[j].trim());
            }
            for (int i = 0; i < rows; i++) System.arraycopy(parsed[i], 0, presets[i], 0, 3);
            usingFile = true;
        } catch (Exception e) {
            // unreadable file: keep the values from the code
        }
    }


    //==[SAVE]======================================================================================

    public static void save() {
        StringBuilder text = new StringBuilder();
        for (double[] p : ShooterConstants.PRESETS) {
            text.append(String.format(Locale.US, "%.2f,%.4f,%.1f\n", p[0], p[1], p[2]));
        }
        ReadWriteFile.writeFile(FILE, text.toString());
        usingFile = true;
    }


    //==[CLEAR]=====================================================================================

    // Deletes the saved file and puts the presets back to the values written in ShooterConstants.
    public static void clear() {
        if (FILE.exists()) FILE.delete();
        double[][] presets = ShooterConstants.PRESETS;
        for (int i = 0; i < presets.length; i++) System.arraycopy(CODE_PRESETS[i], 0, presets[i], 0, 3);
        usingFile = false;
    }


    //==[STATUS]====================================================================================

    public static boolean isUsingFile() { return usingFile; }

    private static double[][] copy(double[][] table) {
        double[][] out = new double[table.length][];
        for (int i = 0; i < table.length; i++) out[i] = table[i].clone();
        return out;
    }
}
