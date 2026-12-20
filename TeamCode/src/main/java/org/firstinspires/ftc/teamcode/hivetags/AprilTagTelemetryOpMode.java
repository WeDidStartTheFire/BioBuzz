package org.firstinspires.ftc.teamcode.hivetags;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.FocusControl;

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;
import java.util.Locale;

/**
 * Telemetry-only webcam check, without the dashboard. Run it first to confirm the camera streams
 * and tags are detected. Prints both SDK 12 detection kinds, singles and clusters.
 *
 * <p>Requires FTC SDK 12.0 or newer.
 */
@TeleOp(name = "AprilTag Telemetry (Webcam)", group = "Vision")
public class AprilTagTelemetryOpMode extends OpMode {

    private static final String CAM_NAME = "Webcam 1";

    /** Set true when the webcam is mounted upside down, so frames are rotated back. */
    private static final boolean FLIP_UPSIDE_DOWN = false;

    private AprilTagProcessor aprilTag;
    private VisionPortal portal;
    private String cameraUsedName = CAM_NAME;
    private boolean controlsTried = false;
    private String expText = "not tried yet";
    private String focusText = "not tried yet";

    @Override
    public void init() {
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(false)
                .setDrawCubeProjection(false)
                .setDrawTagOutline(true)
                .setDrawTagID(true)
                .build();
        AprilTagConfig flipConfig = new AprilTagConfig();
        flipConfig.flipUpsideDown = FLIP_UPSIDE_DOWN;
        // Same name resolution as the dashboard OpMode: exact config match, else
        // the only configured webcam, else a clear failure naming the problem
        // instead of a portal that silently streams from a camera that is not
        // the one on the robot.
        WebcamName webcam = AprilTagDashboardOpMode.resolveWebcam(hardwareMap, CAM_NAME);
        if (webcam == null) {
            throw new IllegalStateException("no USB webcam in the Driver Station config"
                    + " (looked for '" + CAM_NAME + "') - add the webcam in the RC config");
        }
        cameraUsedName = webcam.getDeviceName();
        aprilTag.setDecimation(1f);
        portal = new VisionPortal.Builder()
                .setCamera(webcam)
                .setCameraResolution(new Size(640, 480))
                // MJPEG, not the YUY2 default: Arducam global-shutter cameras
                // (OV9281) do not stream 640x480 in YUY2 at all - that combo is
                // a black screen with zero detections. 640x480 MJPEG works.
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(false)
                // Flip first, so detection sees the upright frame.
                .addProcessor(new UpsideDownFlipProcessor(flipConfig))
                .addProcessor(aprilTag)
                .build();
    }

    @Override
    public void loop() {
        try {
            loopOnce();
        } catch (Throwable e) {
            // A failed read should not end the run. Report it on the Driver Station.
            telemetry.addLine("loop failed - " + e);
        }
    }

    /**
     * One shot once streaming: ask for auto exposure and continuous autofocus,
     * trying the modes webcams actually offer, and remember what the camera
     * answered so telemetry can say it instead of silently doing nothing.
     */
    private void tryControlsOnce() {
        if (controlsTried || portal == null) {
            return;
        }
        try {
            if (portal.getCameraState() != VisionPortal.CameraState.STREAMING) {
                return;
            }
        } catch (Throwable e) {
            return;
        }
        controlsTried = true;
        try {
            ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
            if (exposure != null && exposure.isExposureSupported()) {
                expText = "refused all auto modes";
                for (ExposureControl.Mode m : new ExposureControl.Mode[]{
                        ExposureControl.Mode.Auto, ExposureControl.Mode.ContinuousAuto,
                        ExposureControl.Mode.AperturePriority,
                        ExposureControl.Mode.ShutterPriority}) {
                    if (exposure.isModeSupported(m) && exposure.setMode(m)) {
                        expText = m.name();
                        break;
                    }
                }
                try {
                    expText += " (now " + exposure.getMode() + ")";
                } catch (Throwable ignored) {
                }
            } else {
                expText = "not supported by this camera";
            }
        } catch (Throwable e) {
            expText = "failed: " + e;
        }
        try {
            FocusControl focus = portal.getCameraControl(FocusControl.class);
            if (focus != null) {
                focusText = "refused ContinuousAuto/Auto (fixed-focus lens?)";
                for (FocusControl.Mode m : new FocusControl.Mode[]{
                        FocusControl.Mode.ContinuousAuto, FocusControl.Mode.Auto}) {
                    if (focus.isModeSupported(m) && focus.setMode(m)) {
                        focusText = m.name();
                        break;
                    }
                }
                try {
                    focusText += " (now " + focus.getMode() + ")";
                } catch (Throwable ignored) {
                }
            } else {
                focusText = "not supported by this camera";
            }
        } catch (Throwable e) {
            focusText = "failed: " + e;
        }
    }

    private void loopOnce() {
        tryControlsOnce();
        List<AprilTagDetection> detections = aprilTag.getDetections();

        telemetry.addData("cam", portal.getCameraState().name());
        telemetry.addData("camera", cameraUsedName);
        telemetry.addData("fps", "%.1f", portal.getFps());
        telemetry.addData("res/fmt", "640x480 MJPEG");
        telemetry.addData("exp mode", expText);
        telemetry.addData("focus", focusText);
        telemetry.addData("detections", detections.size());

        for (AprilTagDetection detection : detections) {
            telemetry.addLine("");

            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                telemetry.addLine(String.format(Locale.US, "==== CLUSTER %s IDs %s (%d%% visible)",
                        cluster.metadata == null ? "?" : cluster.metadata.name,
                        AprilTagDashboardOpMode.clusterMemberIds(cluster.metadata),
                        cluster.percentClusterFound));
            } else if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                if (single.metadata != null) {
                    telemetry.addLine(String.format(Locale.US, "==== (ID %d) %s",
                            single.id, single.metadata.name));
                } else {
                    telemetry.addLine(String.format(Locale.US, "==== (ID %d) no metadata", single.id));
                }
            }

            // ftcPose is null when the SDK could not solve a pose.
            if (detection.ftcPose == null) {
                telemetry.addLine("no pose for this tag (poseless detection)");
                continue;
            }
            telemetry.addLine(String.format(Locale.US, "XYZ %6.1f %6.1f %6.1f  (inch)",
                    detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
            telemetry.addLine(String.format(Locale.US, "PRY %6.1f %6.1f %6.1f  (deg)",
                    detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
            telemetry.addLine(String.format(Locale.US, "RBE %6.1f %6.1f %6.1f  (inch, deg, deg)",
                    detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));

            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                telemetry.addLine(String.format(Locale.US, "hamming %d  margin %.1f",
                        single.hamming, single.decisionMargin));
            }
        }
    }

    @Override
    public void stop() {
        if (portal != null) {
            portal.close();
            portal = null;
        }
    }
}
