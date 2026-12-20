package org.firstinspires.ftc.teamcode.autos.paths;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.enums.Color;

public class Paths_Shoot extends AutoPaths {

    public static final Color pathsColor = Color.BLUE;
    private Pose start, path1, path1Control1;

    public Paths_Shoot(Color pathsColor, Color autoColor) {
        super(pathsColor, autoColor);
    }

    @Override
    public Pose start() {
        return start;
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    @Override
    protected void buildPoints() {
        start = poseFactory.of(82.1792, 11.3138, 90);
        path1 = poseFactory.of(12.589, 108.0755, 180);
        path1Control1 = poseFactory.of(14.478, 28.5485, 0);
    }
}
