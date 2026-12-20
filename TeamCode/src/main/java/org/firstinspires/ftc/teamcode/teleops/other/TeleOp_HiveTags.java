package org.firstinspires.ftc.teamcode.teleops.other;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.MatchContext;
import org.firstinspires.ftc.teamcode.enums.Color;
import org.firstinspires.ftc.teamcode.enums.Hardware;
import org.firstinspires.ftc.teamcode.hivetags.AprilTagConfig;
import org.firstinspires.ftc.teamcode.hivetags.AprilTagTargeting;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.mechanisms.Webcam;
import org.firstinspires.ftc.teamcode.utils.TelemetryUtils;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

@TeleOp(name = "HiveTags_TeleOp", group = "B")
public class TeleOp_HiveTags extends OpMode {
    Robot robot;
    WebcamName webcamName;
    AprilTagProcessor processor;
    private TelemetryUtils tm;
    AprilTagConfig config;
    AprilTagDetection nearest = null;
    boolean tipped;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, telemetry, new MatchContext(MatchContext.Mode.TELEOP, Color.BLUE));
        tm = robot.tm();
        webcamName = robot.webcam.getWebcam();
        config = new AprilTagConfig();
        processor = new AprilTagProcessor.Builder()
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setOutputUnits(DistanceUnit.CM, AngleUnit.DEGREES)
                .build();

        VisionPortal.Builder builder = new VisionPortal.Builder();
        builder.setCamera(webcamName);
        builder.setCameraResolution(new Size(640, 480));
        builder.addProcessor(processor);

        VisionPortal visionPortal = builder.build();
    }

    @Override
    public void loop() {
        for (AprilTagDetection detection : processor.getDetections()) {
            if (detection.ftcPose != null && (nearest == null || detection.ftcPose.range < nearest.ftcPose.range)) {
                nearest = detection;
            }
        }

        tipped = nearest != null && AprilTagConfig.isTipped(
                nearest.ftcPose.pitch,
                config.hiveBaselinePitchDeg,
                config.hiveTippedThresholdDeg
        );

        tm.print("Does detections exist? ", !processor.getDetections().isEmpty(), TelemetryUtils.PrintLevel.INFO);
        if (processor.getDetections() != null) tm.print("Detections: ", processor.getDetections(), TelemetryUtils.PrintLevel.INFO);
        tm.print("Tipped? ", tipped, TelemetryUtils.PrintLevel.INFO);

        tm.update();
    }
}
