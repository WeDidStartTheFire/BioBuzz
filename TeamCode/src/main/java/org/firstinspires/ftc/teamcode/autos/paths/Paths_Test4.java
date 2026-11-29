package org.firstinspires.ftc.teamcode.autos.paths;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.enums.Color;

public class Paths_Test4 extends AutoPaths {

    private static final Color pathsColor = Color.RED;
    private Pose start, path1,
            path1Segment1Start, path1Segment1End, path1Segment2Target, path1Segment3Start,
            path1Segment3End, point2Start, point2, point3, point3Control1, point3Control2,
            point3Segment1Start, point3Segment1End, point3Segment2Start, point3Segment2End,
            point3Segment3Start, point3Segment3End, point4Start, point4, point5,
            point5Segment1Start, point5Segment1End, point5Segment2Start, point5Segment2End,
            point5Segment3Start, point5Segment3End, point5Segment4Start, point5Segment4End,
            point6Start, point6, point6Control1, point6Control2, point6Control3, point6Control4;

    public Paths_Test4(Color pathsColor, Color autoColor) {
        super(pathsColor, autoColor);
    }

    @Override
    public Pose start() {
        return start;
    }

    @Override
    protected void buildPoints() {
        start = poseFactory.of(9.375, 9.375, 90);
        path1 = poseFactory.of(106.5, 35, 180);
        path1Segment1Start = poseFactory.of(106.5, 35, 90);
        path1Segment1End = poseFactory.of(106.5, 35, 116);
        path1Segment2Target = poseFactory.of(-2.5, 144, 0);
        path1Segment3Start = poseFactory.of(106.5, 35, 126);
        path1Segment3End = poseFactory.of(106.5, 35, 180);
        point2Start = poseFactory.of(106.5, 35, 180);
        point2 = poseFactory.of(106.5, 105, 180);
        point3 = poseFactory.of(51.5, 118.75, 180);
        point3Control1 = poseFactory.of(81.5, 135, 0);
        point3Control2 = poseFactory.of(58.5, 105, 0);
        point3Segment1Start = poseFactory.of(51.5, 118.75, 180);
        point3Segment1End = poseFactory.of(51.5, 118.75, 105);
        point3Segment2Start = poseFactory.of(51.5, 118.75, 105);
        point3Segment2End = poseFactory.of(51.5, 118.75, 250);
        point3Segment3Start = poseFactory.of(51.5, 118.75, 250);
        point3Segment3End = poseFactory.of(51.5, 118.75, 180);
        point4Start = poseFactory.of(51.5, 118.75, 180);
        point4 = poseFactory.of(71, 118.75, 270);
        point5 = poseFactory.of(71.4027, 21.9132, -180);
        point5Segment1Start = poseFactory.of(71.4027, 21.9132, 180);
        point5Segment1End = poseFactory.of(71.4027, 21.9132, 90);
        point5Segment2Start = poseFactory.of(71.4027, 21.9132, 90);
        point5Segment2End = poseFactory.of(71.4027, 21.9132, 0);
        point5Segment3Start = poseFactory.of(71.4027, 21.9132, 0);
        point5Segment3End = poseFactory.of(71.4027, 21.9132, -90);
        point5Segment4Start = poseFactory.of(71.4027, 21.9132, -90);
        point5Segment4End = poseFactory.of(71.4027, 21.9132, -180);
        point6Start = poseFactory.of(71.4027, 21.9132, 180);
        point6 = poseFactory.of(9.375, 9.375, 90);
        point6Control1 = poseFactory.of(94.75, 0, 0);
        point6Control2 = poseFactory.of(22.75, 70.75, 0);
        point6Control3 = poseFactory.of(46.75, 0, 0);
        point6Control4 = poseFactory.of(46.75, 22.75, 0);
    }

    public Path path1() {
        return Paths.line(start, path1).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(path1Segment1Start, path1Segment1End)).until(0.75, Interpolator.facingPoint(path1Segment2Target)).until(1, Interpolator.linear(path1Segment3Start, path1Segment3End)));
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3Control2, point3).heading(Interpolator.piecewise().until(0.25, Interpolator.linear(point3Segment1Start, point3Segment1End)).until(0.5, Interpolator.linear(point3Segment2Start, point3Segment2End)).until(1, Interpolator.linear(point3Segment3Start, point3Segment3End)));
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).heading(Interpolator.piecewise().until(0.25, Interpolator.linear(point5Segment1Start, point5Segment1End)).until(0.5, Interpolator.linear(point5Segment2Start, point5Segment2End)).until(0.75, Interpolator.linear(point5Segment3Start, point5Segment3End)).until(1, Interpolator.linear(point5Segment4Start, point5Segment4End)));
    }

    public Path path6() {
        return Paths.curve(point6Start, point6Control1, point6Control2, point6Control3, point6Control4, point6).linear(point6Start, point6);
    }
}
