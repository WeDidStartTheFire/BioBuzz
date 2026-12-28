package org.firstinspires.ftc.teamcode.teleops.other;

import static org.firstinspires.ftc.teamcode.utils.TelemetryUtils.PrintLevel.INFO;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.MatchContext;
import org.firstinspires.ftc.teamcode.enums.Color;
import org.firstinspires.ftc.teamcode.hivetags.AprilTagConfig;
import org.firstinspires.ftc.teamcode.hivetags.AprilTagTargeting;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.utils.TelemetryUtils;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterMemberMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.lang.reflect.Field;
import java.util.List;

@TeleOp(name = "HiveTags_TeleOp", group = "B")
public class TeleOp_HiveTags extends OpMode {
    Robot robot;
    WebcamName webcamName;
    AprilTagProcessor processor;
    private TelemetryUtils tm;
    AprilTagConfig config;
    public VisionPortal visionPortal;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, telemetry, new MatchContext(MatchContext.Mode.TELEOP, Color.BLUE));
        tm = robot.tm();
        webcamName = robot.webcam.getWebcam();
        config = new AprilTagConfig();
        processor = new AprilTagProcessor.Builder()
                .setTagLibrary(perTagLibrary())
                .setDrawAxes(false)
                .setDrawCubeProjection(false)
                .setDrawTagOutline(true)
                .setDrawTagID(true)
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .build();
        processor.setDecimation(1f);
        processor.setPoseSolver(AprilTagProcessor.PoseSolver.OPENCV_ITERATIVE);


        VisionPortal.Builder builder = new VisionPortal.Builder();
        builder.setCamera(webcamName);
        builder.setCameraResolution(new Size(640, 480));
        builder.addProcessor(processor);
        builder.enableLiveView(true);

        visionPortal = builder.build();
    }

    @Override
    public void loop() {
        List<AprilTagDetection> detections = processor.getDetections();
        boolean isCluster = false;


        AprilTagDetection target = AprilTagTargeting.bestTarget(detections, config);
        if (target == null) tm.print(AprilTagTargeting.noTargetReason(detections, config), INFO);
        else tm.print("range (in)", target.ftcPose.range, INFO);

        AprilTagDetection nearest = null;
        for (AprilTagDetection d : detections) {
            isCluster = d instanceof AprilTagClusterDetection;
            if (d.ftcPose != null
                    && (nearest == null || d.ftcPose.range < nearest.ftcPose.range)) {
                nearest = d;
            }
        }
        double hivePitch = target == null ? Double.NaN : target.ftcPose.pitch;
        boolean isTipped = AprilTagConfig.isTipped(
                hivePitch, config.hiveBaselinePitchDeg,
                config.hiveTippedThresholdDeg
        );

        tm.print("Does detections exist? ", !detections.isEmpty(), INFO);
        tm.print("Detections: ", detections, INFO);
        tm.print("Tipped? ", isTipped, INFO);
        tm.print("Is Cluster?", isCluster, INFO);

        tm.update();
    }

    static AprilTagLibrary perTagLibrary() {
        AprilTagLibrary gameLibrary = AprilTagGameDatabase.getCurrentGameTagLibrary();
        AprilTagLibrary.Builder builder = new AprilTagLibrary.Builder().setAllowOverwrite(true);
        builder.addTags(gameLibrary);
        try {
            for (AprilTagClusterMetadata cluster : gameLibrary.getAllClusters()) {
                java.util.List<?> members = clusterMembersOf(cluster);
                int index = 0;
                for (Object member : members) {
                    AprilTagClusterMemberMetadata tag = (AprilTagClusterMemberMetadata) member;
                    index++;
                    // The RED/BLUE prefix is what the alliance rule reads. A member's
                    // tagsize is stored in the cluster's own distance unit (that is how
                    // the SDK's cluster pose solve reads it), so carry that unit over
                    // instead of assuming inches: ranges stay correct for any library.
                    builder.addTag(
                            new AprilTagMetadata(
                                    tag.id, cluster.name + " " + index,
                                    tag.tagsize,
                                    cluster.distanceUnit == null
                                            ? DistanceUnit.INCH : cluster.distanceUnit
                            )
                    );
                }
            }
        } catch (Throwable e) {
            // Fall back to the stock library rather than to tags with no pose.
            builder = new AprilTagLibrary.Builder();
            builder.addLibrary(gameLibrary);
        }
        return builder.build();
    }

    static java.util.List<?> clusterMembersOf(AprilTagClusterMetadata cluster) {
        if (cluster == null) {
            return java.util.Collections.emptyList();
        }
        try {
            Field members = AprilTagClusterMetadata.class.getDeclaredField("clusterMembers");
            members.setAccessible(true);
            Object list = members.get(cluster);
            if (list instanceof java.util.List) {
                return (java.util.List<?>) list;
            }
        } catch (Throwable ignored) {
            // fall through to the field scan
        }
        for (Field f : AprilTagClusterMetadata.class.getDeclaredFields()) {
            if (!java.util.List.class.isAssignableFrom(f.getType())) {
                continue;
            }
            try {
                f.setAccessible(true);
                Object list = f.get(cluster);
                if (list instanceof java.util.List) {
                    return (java.util.List<?>) list;
                }
            } catch (Throwable ignored) {
                // keep scanning
            }
        }
        return java.util.Collections.emptyList();
    }
}
