package org.firstinspires.ftc.teamcode.hivetags;

import android.graphics.Canvas;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.opencv.core.Mat;
import org.opencv.core.MatOfByte;
import org.opencv.core.MatOfInt;
import org.opencv.core.Point;
import org.opencv.core.Scalar;
import org.opencv.imgcodecs.Imgcodecs;
import org.opencv.imgproc.Imgproc;

import java.util.List;
import java.util.Locale;

/**
 * Encodes VisionPortal frames as JPEG for {@code GET /stream.mjpg}, boxing every detected tag.
 *
 * <p>Runs on the camera thread beside the AprilTag processor and does nothing while no browser
 * is watching. Output is capped near the camera's own rate and uses reduced JPEG quality rather
 * than reduced resolution: a 640x480 frame at quality 70 is a few tens of kB, small enough for
 * wifi alongside the JSON polling.
 *
 * <p>Register it before the AprilTag processor so it sees the unmodified frame. Boxes come from
 * the previous loop's detections, so they trail the image by about a frame.
 */
public class MjpegFrameGrabber implements VisionProcessor {

    /** About 30 fps, the camera's own rate. */
    private static final long MIN_ENCODE_INTERVAL_NS = 33_000_000L;
    private static final int JPEG_QUALITY = 70;
    /** BGR, matching the frame being encoded. */
    private static final Scalar TAG_COLOR = new Scalar(0, 255, 0);
    private static final Scalar LABEL_SHADOW = new Scalar(0, 0, 0);

    private volatile AprilTagDashboardServer server;
    private volatile List<AprilTagDetection> detections = java.util.Collections.emptyList();
    private final Mat bgr = new Mat();
    private final MatOfByte jpeg = new MatOfByte();
    private final MatOfInt quality = new MatOfInt(Imgcodecs.IMWRITE_JPEG_QUALITY, JPEG_QUALITY);
    private long lastEncodeNanos;
    private volatile String lastError = "";

    public void setServer(AprilTagDashboardServer server) {
        this.server = server;
    }

    /**
     * Detections to box on the next frame. The list is replaced whole, never edited, so the camera
     * thread can read it while the loop builds the next one.
     */
    public void setDetections(List<AprilTagDetection> detections) {
        this.detections = detections == null
                ? java.util.Collections.<AprilTagDetection>emptyList() : detections;
    }

    public String error() {
        return lastError;
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        // Nothing to size; the portal may change resolution on a rebuild.
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        AprilTagDashboardServer s = server;
        if (s == null || !s.wantsFrames() || frame == null || frame.empty()) {
            return null; // nobody is watching: leave the loop budget to AprilTag
        }
        long now = System.nanoTime();
        if (now - lastEncodeNanos < MIN_ENCODE_INTERVAL_NS) {
            return null;
        }
        lastEncodeNanos = now;
        try {
            // VisionPortal hands processors an RGBA frame; JPEG wants 3 channels.
            Imgproc.cvtColor(frame, bgr, Imgproc.COLOR_RGBA2BGR);
            annotate();
            Imgcodecs.imencode(".jpg", bgr, jpeg, quality);
            if (!jpeg.empty()) {
                s.publishFrame(jpeg.toArray());
                lastError = "";
            }
        } catch (Throwable e) {
            // If encoding fails, the page shows "no frames" and the OpMode keeps running.
            lastError = "video: " + e;
        }
        return null;
    }

    /**
     * Only single detections have corners. A cluster has one pose and no per-tag pixels, so
     * clusters are not boxed.
     */
    private void annotate() {
        List<AprilTagDetection> current = detections;
        if (current.isEmpty()) {
            return;
        }
        double scale = bgr.cols() >= 1000 ? 0.8 : 0.5;
        for (AprilTagDetection d : current) {
            if (!(d instanceof AprilTagSingleDetection)) {
                continue;
            }
            AprilTagSingleDetection tag = (AprilTagSingleDetection) d;
            Point[] corners = tag.corners;
            if (corners == null || corners.length < 4) {
                continue;
            }
            double left = corners[0].x;
            double top = corners[0].y;
            for (int i = 0; i < 4; i++) {
                Imgproc.line(bgr, corners[i], corners[(i + 1) % 4], TAG_COLOR, 2, Imgproc.LINE_AA, 0);
                left = Math.min(left, corners[i].x);
                top = Math.min(top, corners[i].y);
            }
            String label = tag.ftcPose == null
                    ? "ID " + tag.id
                    : String.format(Locale.US, "ID %d  %.0f in", tag.id, tag.ftcPose.range);
            // Keep the label inside the frame; a tag at the top edge would put it off-image.
            Point at = new Point(left, Math.max(top - 6, 14));
            Imgproc.putText(bgr, label, new Point(at.x + 1, at.y + 1),
                    Imgproc.FONT_HERSHEY_SIMPLEX, scale, LABEL_SHADOW, 3, Imgproc.LINE_AA, false);
            Imgproc.putText(bgr, label, at,
                    Imgproc.FONT_HERSHEY_SIMPLEX, scale, TAG_COLOR, 1, Imgproc.LINE_AA, false);
        }
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasDensity,
                            Object userContext) {
        // No Driver Station overlay. The boxes are drawn into the JPEG sent to the browser.
    }
}
