package org.firstinspires.ftc.teamcode.utils;

import androidx.annotation.Nullable;

import java.io.BufferedReader;
import java.io.FileReader;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

public class Configuration {

    private final TelemetryUtils tm;

    public Configuration(TelemetryUtils tm) {
        this.tm = tm;
    }

    // This may or may not be slow, but research may be useful to determine if this is a good way
    // to do this
    @Nullable
    public String readLine(int line) {
        try (BufferedReader reader = new BufferedReader(new FileReader("bot_config.txt"))) {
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
    public List<String> read() {
        try (BufferedReader reader = new BufferedReader(new FileReader("bot_config.txt"))) {
            List<String> config = new ArrayList<>();
            while (reader.readLine() != null && !reader.readLine().isEmpty()) {
                config.add(reader.readLine());
            }
            return config;
        } catch (IOException e) {
            tm.print("[ERROR] Something went wrong when reading the file, ", e, TelemetryUtils.PrintLevel.INFO);
            return null;
        }
    }
}
