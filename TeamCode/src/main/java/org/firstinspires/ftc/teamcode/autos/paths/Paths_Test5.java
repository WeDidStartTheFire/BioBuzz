package org.firstinspires.ftc.teamcode.autos.paths;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.enums.Color;

public class Paths_Test5 extends AutoPaths {

    private static final Color pathsColor = Color.BLUE;
    private Pose start,
            point1,
            path1Start,
            path1,
            point3,
            point3Segment1Start,
            point3Segment1End,
            point3Segment2Start,
            point3Segment2End,
            point4Start,
            point4,
            point5Start,
            point5,
            point6,
            point6Segment1Start,
            point6Segment1End,
            point6Segment2Start,
            point6Segment2End,
            point7, point7Control1,
            point7Control2,
            point7Segment1Start, point7Segment1End, point7Segment2Start, point7Segment2End,
            point8, point8Segment1Start, point8Segment1End, point8Segment2Start, point8Segment2End;

    public Paths_Test5(Color autoColor) {
        super(pathsColor, autoColor);
    }

    @Override
    public Pose start() {
        return start;
    }

    @Override
    protected void buildPoints() {
        start = poseFactory.of(80.25, 132.25, 270);
        point1 = poseFactory.of(80.24, 132.24, 270);
        path1Start = poseFactory.of(80.24, 132.24, 270);
        path1 = poseFactory.of(128.6434, 94.8969, 0);
        point3 = poseFactory.of(120, 94.9, -150);
        point3Segment1Start = poseFactory.of(120, 94.9, 0);
        point3Segment1End = poseFactory.of(120, 94.9, 0);
        point3Segment2Start = poseFactory.of(120, 94.9, 0);
        point3Segment2End = poseFactory.of(120, 94.9, 210);
        point4Start = poseFactory.of(120, 94.9, 210);
        point4 = poseFactory.of(118.6616, 22.5843, 145);
        point5Start = poseFactory.of(118.6616, 22.5843, 145);
        point5 = poseFactory.of(94.3027, 12.9053, 270);
        point6 = poseFactory.of(94.2802, 22.4629, 120);
        point6Segment1Start = poseFactory.of(94.2802, 22.4629, 270);
        point6Segment1End = poseFactory.of(94.2802, 22.4629, 270);
        point6Segment2Start = poseFactory.of(94.2802, 22.4629, 270);
        point6Segment2End = poseFactory.of(94.2802, 22.4629, 120);
        point7 = poseFactory.of(132.0314, 132.4442, 90);
        point7Control1 = poseFactory.of(121.5354, 45.0813, 0);
        point7Control2 = poseFactory.of(117.4873, 102.1229, 0);
        point7Segment1Start = poseFactory.of(132.0314, 132.4442, 120);
        point7Segment1End = poseFactory.of(132.0314, 132.4442, 180);
        point7Segment2Start = poseFactory.of(132.0314, 132.4442, 180);
        point7Segment2End = poseFactory.of(132.0314, 132.4442, 90);
        point8 = poseFactory.of(117.3203, 124.7704, 230);
        point8Segment1Start = poseFactory.of(117.3203, 124.7704, 90);
        point8Segment1End = poseFactory.of(117.3203, 124.7704, 90);
        point8Segment2Start = poseFactory.of(117.3203, 124.7704, 90);
        point8Segment2End = poseFactory.of(117.3203, 124.7704, 230);
    }

    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(path1Start, path1).linear(path1Start, path1);
    }

    public Path path3() {
        return Paths.line(path1, point3).heading(Interpolator.piecewise().until(0.35, Interpolator.linear(point3Segment1Start, point3Segment1End)).until(1, Interpolator.linear(point3Segment2Start, point3Segment2End)));
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point5, point6).heading(Interpolator.piecewise().until(0.35, Interpolator.linear(point6Segment1Start, point6Segment1End)).until(1, Interpolator.linear(point6Segment2Start, point6Segment2End)));
    }

    public Path path7() {
        return Paths.curve(point6, point7Control1, point7Control2, point7).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(point7Segment1Start, point7Segment1End)).until(1, Interpolator.linear(point7Segment2Start, point7Segment2End)));
    }

    public Path path8() {
        return Paths.line(point7, point8).heading(Interpolator.piecewise().until(0.65, Interpolator.linear(point8Segment1Start, point8Segment1End)).until(1, Interpolator.linear(point8Segment2Start, point8Segment2End)));
    }
}