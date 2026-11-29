package org.firstinspires.ftc.teamcode.utils;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import android.provider.ContactsContract;

import androidx.annotation.Nullable;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.util.List;

public class Configuration {

    private final TelemetryUtils tm;
    private final File dir;
    private final File file;

    public Configuration(TelemetryUtils tm, File dir, File file) {
        this.tm = tm;
        this.dir = dir;
        this.file = file;
    }

    // This may or may not be slow, but research may be useful to determine if this is a good way
    // to do this
    @Nullable
    public String readLine(int line) {
        try (BufferedReader reader = new BufferedReader(new FileReader(file))) {
            for (int x = 0; x < line; x++) {
                reader.readLine();
            }
            return reader.readLine();
        } catch (IOException e) {
            tm.print("[ERROR] Something went wrong when reading the file, ", e, TelemetryUtils.PrintLevel.INFO);
            return null;
        }
    }

    @Nullable
    public Object[] read() {
        try (BufferedReader reader = new BufferedReader(new FileReader(file))) {
            return reader.lines().toArray();
        } catch (IOException e) {
            tm.print("[ERROR] Something went wrong when reading the file, ", e, TelemetryUtils.PrintLevel.INFO);
            return null;
        }
    }

    public void createConfig(List<String> content) {
        try (BufferedWriter writer = new BufferedWriter(new FileWriter(file))) {
            tm.print("Writing to config...", TelemetryUtils.PrintLevel.VERBOSE);
            for (String line : content) {
                writer.write(line);
                writer.newLine();
            }
            tm.print("Done writing to config!", TelemetryUtils.PrintLevel.VERBOSE);
        } catch (IOException e) {
            tm.print("[ERROR] Something went wrong when writing to the file, ", e, TelemetryUtils.PrintLevel.INFO);
        }
    }
}
