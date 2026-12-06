package org.firstinspires.ftc.teamcode.hivetags;

import org.opencv.core.Rect;

import java.util.Locale;

/**
 * One detected ball: its colour band, its place in the camera frame, and the shape numbers the
 * pipeline filtered on.
 *
 * <p>Immutable, because the OpMode reads blobs from its loop while the camera thread builds the
 * next frame's list.
 */
public final class BallBlob {

    public final BallColor color;
    /** Contour area, in camera pixels. */
    public final double area;
    /** Bounding box in camera pixels: {@code left, top} is its top-left corner. */
    public final int left;
    public final int top;
    public final int width;
    public final int height;
    /** Bounding-box width / height. 1.0 is square. */
    public final double aspect;
    /** Contour area / bounding-box area, 0..1. A circle fills about 0.79 of its box. */
    public final double fill;

    public BallBlob(BallColor color, double area, Rect bound, double aspect, double fill) {
        this.color = color;
        this.area = area;
        this.left = bound.x;
        this.top = bound.y;
        this.width = bound.width;
        this.height = bound.height;
        this.aspect = aspect;
        this.fill = fill;
    }

    public double centerX() {
        return left + width / 2.0;
    }

    public double centerY() {
        return top + height / 2.0;
    }

    @Override
    public String toString() {
        return String.format(Locale.US, "%s(%d,%d %dx%d area=%.0f fill=%.2f)",
                color, left, top, width, height, area, fill);
    }
}
