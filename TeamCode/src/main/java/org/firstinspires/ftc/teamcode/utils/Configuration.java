package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.enums.Robots;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;
import java.util.Objects;

public final class Configuration {
    public static Robots CURRENT_ROBOT = getCurrentRobot(); // Can probably be final, but isn't just for testing reasons
    public static String DIR; // Purely for testing so I can find the file.

    private static Robots getCurrentRobot() {
        File configFile = AppUtil.getInstance().getSettingsFile("robot.txt");
        if (!configFile.exists()) {
            ReadWriteFile.writeFile(configFile, "A"); // Will need manually changed in case robot is not A.
            DIR = configFile.getAbsolutePath();
            return Robots.A;
        } else {
            DIR = configFile.getAbsolutePath();
            if (Objects.equals(ReadWriteFile.readFile(configFile), "A")) {
                return Robots.A;
            } else if (Objects.equals(ReadWriteFile.readFile(configFile), "B")) {
                return Robots.B;
            } else if (Objects.equals(ReadWriteFile.readFile(configFile), "C")) {
                return Robots.C;
            } else {
                return Robots.A;
            }
        }
    }

    public static double get(double a, double b, double c) {
        switch (CURRENT_ROBOT) {
            case A:
                return a;
            case B:
                return b;
            case C:
                return c;
            default:
                return a;
        }
    }

    // Add more get() functions for other types
}