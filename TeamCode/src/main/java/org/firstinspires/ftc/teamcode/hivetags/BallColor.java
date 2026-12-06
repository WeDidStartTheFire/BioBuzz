package org.firstinspires.ftc.teamcode.hivetags;

/**
 * Game-piece colours the ball detector looks for. Pixel thresholds live in the pipeline, not
 * here, because they depend on the field's lighting.
 */
public enum BallColor {

    YELLOW(0xFFFFEB3B),
    RED(0xFFF44336),
    BLUE(0xFF2196F3);

    public final int argb;

    BallColor(int argb) {
        this.argb = argb;
    }
}
