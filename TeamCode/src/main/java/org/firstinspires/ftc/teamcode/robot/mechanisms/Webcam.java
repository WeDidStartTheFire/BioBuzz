package org.firstinspires.ftc.teamcode.robot.mechanisms;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.enums.Hardware;
import org.firstinspires.ftc.teamcode.robot.HardwareInitializer;
import org.firstinspires.ftc.teamcode.robot.Subsystem;
import org.firstinspires.ftc.teamcode.utils.TelemetryUtils;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.List;

public class Webcam implements Subsystem {
    public final WebcamName webcam;
    private AprilTagProcessor processor;
    private VisionPortal visionPortal;
    private List<AprilTagDetection> detections = new ArrayList<>();
    private final TelemetryUtils tm;

    public Webcam(HardwareMap hardwareMap, TelemetryUtils tm) {
        this.tm = tm;
        webcam = HardwareInitializer.init(hardwareMap, tm, Hardware.WEBCAM);
    }

    public List<AprilTagDetection> getDetections() {
        return detections;
    }

    public AprilTagProcessor getAprilTagProcessor() {
        return processor;
    }

    public WebcamName getWebcam() {
        return webcam;
    }

    @Override
    public void readSensors() {
        detections = processor.getDetections();
    }

    @Override
    public void think() {

    }

    @Override
    public void update() {

    }

    @Override
    public void stop() {
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}
