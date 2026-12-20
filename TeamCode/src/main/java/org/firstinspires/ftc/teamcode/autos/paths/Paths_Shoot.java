package org.firstinspires.ftc.teamcode.autos.paths;

import static com.pedropathing.api.Paths.curve;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.enums.Color;

public class Paths_Shoot extends AutoPaths {

    public static final Color pathsColor = Color.RED;
    private Pose start, path1, path1Control1;

    public Paths_Shoot(Color pathsColor, Color autoColor) {
        super(pathsColor, autoColor);
    }

    @Override
    public Pose start() {
        return start;
    }

    public Path path1() {
        return curve(
                poseFactory.of(81.400, 10.250, 0.0),
                poseFactory.of(75.325, 23.893, 0.0),
                poseFactory.of(128.370, 24.000, 0.0)
        ).constant(Math.toRadians(90));
    }

    @Override
    protected void buildPoints() {
        start = poseFactory.of(82.1792, 11.3138, 90);
        path1 = poseFactory.of(12.589, 108.0755, 180);
        path1Control1 = poseFactory.of(14.478, 28.5485, 0);
    }
}
