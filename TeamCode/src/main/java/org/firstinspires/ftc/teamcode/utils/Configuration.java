package org.firstinspires.ftc.teamcode.utils;

import org.firstinspires.ftc.teamcode.enums.Robots;

import java.io.BufferedReader;
import java.io.FileReader;
import java.util.Objects;

public final class Configuration {
    public static Robots CURRENT_ROBOT = getCurrentRobot(); // Can probably be final, but isn't just for testing reasons

    private static Robots getCurrentRobot() {
        try {
            BufferedReader reader = new BufferedReader(new FileReader("robot.txt"));
            if (Objects.equals(reader.readLine(), "A")) {
                return Robots.A;
            } else if (Objects.equals(reader.readLine(), "B")) {
                return Robots.B;
            } else if (Objects.equals(reader.readLine(), "C")) {
                return Robots.C;
            } else {
                return Robots.A;
            }
        } catch (Exception ignored) {
            return Robots.A;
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