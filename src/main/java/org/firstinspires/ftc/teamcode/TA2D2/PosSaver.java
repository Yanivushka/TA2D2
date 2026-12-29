package org.firstinspires.ftc.teamcode.TA2D2;

import com.google.gson.Gson;
import com.google.gson.GsonBuilder;
import com.google.gson.JsonParseException;

import java.io.FileWriter;
import java.io.FileReader;
import java.io.IOException;

/** Saves a position to a file, so it survives between OpModes (for example autonomous to TeleOp). */
public class PosSaver {

    public static final String BASE_PATH = "/sdcard/FIRST/pos.json";

    // NaN until set, so a value missing from the file is noticed
    public double x = Double.NaN;
    public double y = Double.NaN;
    public double z = Double.NaN; // heading in radians when used for a robot pose

    // Save function that takes x, y, z directly. An invalid position is not saved, the old file stays.
    public static void saveToJson(double x, double y, double z) {
        PosSaver pos = new PosSaver();
        pos.x = x;
        pos.y = y;
        pos.z = z;
        // Gson throws on NaN and infinity, which would crash the OpMode
        if (!pos.isValid()) return;

        Gson gson = new GsonBuilder().setPrettyPrinting().create();
        try (FileWriter writer = new FileWriter(BASE_PATH)) {
            gson.toJson(pos, writer);
        } catch (IOException e) {
            e.printStackTrace();
        }
    }

    // Reads the JSON file. Returns null if it is missing, empty or damaged.
    public static PosSaver readFile() {
        Gson gson = new Gson();
        try (FileReader reader = new FileReader(BASE_PATH)) {
            PosSaver pos = gson.fromJson(reader, PosSaver.class);
            return pos != null && pos.isValid() ? pos : null;
        } catch (IOException | JsonParseException e) {
            return null;
        }
    }

    /** True when all three values are real numbers. */
    private boolean isValid() {
        return Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(z);
    }
}
