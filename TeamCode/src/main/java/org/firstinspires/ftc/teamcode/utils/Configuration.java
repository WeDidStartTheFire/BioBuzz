package org.firstinspires.ftc.teamcode.utils;

import androidx.annotation.Nullable;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;

public class Configuration {
    TelemetryUtils tm;
    BufferedReader reader;

    public Configuration(TelemetryUtils tm) {
        this.tm = tm;
    }

    public void createNew(String name) {
        BufferedWriter writer;
        File file;

        file = new File("robot.txt");
        try {
            writer = new BufferedWriter(new FileWriter(file));
        } catch (IOException e) {
            throw new RuntimeException(e);
        }

        if (file.canWrite()) {
            Utils.addLine(writer, name);
        } else {
            tm.warn(TelemetryUtils.ErrorLevel.CRITICAL, "The config is read-only!");
        }
    }

    @Nullable
    public Object[] read() {
        try {
            reader = new BufferedReader(new FileReader("robot.txt"));
            return reader.lines().toArray();
        } catch (IOException e) {
            tm.warn(TelemetryUtils.ErrorLevel.CRITICAL, String.join(" ", "Failed to read config", e.toString()));
        }
        return null;
    }
}
