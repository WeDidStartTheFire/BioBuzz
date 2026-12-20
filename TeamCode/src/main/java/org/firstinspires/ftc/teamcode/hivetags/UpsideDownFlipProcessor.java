package org.firstinspires.ftc.teamcode.hivetags;

import android.graphics.Canvas;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Core;
import org.opencv.core.Mat;

/**
 * Rotates every frame 180 degrees in place while {@code config.flipUpsideDown} is on,
 * for a camera mounted upside down.
 *
 * <p>AprilTag detection itself does not care which way up a tag is, but everything
 * derived from the image does: an upside-down camera makes every tag read about
 * 180 degrees of roll (so the scorable rule rejects all of them), swaps the sign of
 * bearing and elevation, and shows an upside-down live view. Rotating the frame
 * back before anything else looks at it fixes all three at once.
 *
 * <p>Register this processor <b>first</b> in the VisionPortal. VisionPortal hands
 * the same {@link Mat} to each processor in order, so a flip here is what the
 * AprilTag processor detects on, what the frame grabber boxes on the live view
 * (corners stay aligned), and what the Driver Station preview shows. The flag is
 * read on every frame, so the dashboard toggle applies live, with no portal
 * rebuild. When it is off this processor is a pass-through.
 */
public class UpsideDownFlipProcessor implements VisionProcessor {

    private final AprilTagConfig config;
    /** Scratch target, so the frame is never rotated onto itself mid-operation. */
    private final Mat rotated = new Mat();

    public UpsideDownFlipProcessor(AprilTagConfig config) {
        this.config = config;
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        // Nothing to size; the portal may change resolution on a rebuild.
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        if (frame != null && !frame.empty() && config != null && config.flipUpsideDown) {
            Core.rotate(frame, rotated, Core.ROTATE_180);
            rotated.copyTo(frame);
        }
        return null;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasDensity,
                            Object userContext) {
        // No overlay of its own; the rotation happens in the frame itself.
    }
}
