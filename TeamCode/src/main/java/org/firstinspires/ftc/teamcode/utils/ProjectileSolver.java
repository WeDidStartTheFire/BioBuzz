package org.firstinspires.ftc.teamcode.utils;

import static org.firstinspires.ftc.teamcode.constants.LaunchConstants.BLUE_AUDIENCE_TARGET;
import static org.firstinspires.ftc.teamcode.constants.LaunchConstants.BLUE_STAGE_TARGET;
import static org.firstinspires.ftc.teamcode.constants.LaunchConstants.LAUNCHER_ANGLE;
import static org.firstinspires.ftc.teamcode.constants.LaunchConstants.LAUNCHER_HEIGHT;
import static org.firstinspires.ftc.teamcode.constants.LaunchConstants.RED_AUDIENCE_TARGET;
import static org.firstinspires.ftc.teamcode.constants.LaunchConstants.RED_STAGE_TARGET;
import static java.lang.Math.abs;
import static java.lang.Math.sqrt;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.PoseGetter;
import org.firstinspires.ftc.teamcode.enums.Color;

public class ProjectileSolver {
    static final double g = 386.0885826772; // Constant for gravity in in/s^2

    public static class LaunchSolution {

        /// Launch speed magnitude (in/s; relative to robot motion)
        public final double w;

        /// Horizontal azimuth (radians, degrees?)
        public final double phi;

        /// Time from launch for projectile to reach target in seconds
        public final double t;

        LaunchSolution(double w, double phi, double t) {
            this.w = w;
            this.phi = phi;
            this.t = t;
        }
    }

    /**
     * Gets the launch solution for the specified robot pose.
     *
     * @param pose Robot pose to calculate launch solution for
     * @return LaunchSolution containing launch parameters, or null if no solution exists
     */
    public static @Nullable LaunchSolution getLaunchSolution(@NonNull Pose pose,
                                                             @Nullable Velocity vel,
                                                             @Nullable Color color) {
        Position targetPose;

        if (color == Color.RED || color == null) {
            if (pose.y() < 70.75) targetPose = RED_AUDIENCE_TARGET;
            else targetPose = RED_STAGE_TARGET;
        } else {
            if (pose.y() < 70.75) targetPose = BLUE_AUDIENCE_TARGET;
            else targetPose = BLUE_STAGE_TARGET;
        }

        return solveLaunch(pose.x(), pose.y(), LAUNCHER_HEIGHT,
                vel == null ? 0 : vel.vx, vel == null ? 0 : vel.vy,
                targetPose.x, targetPose.y, targetPose.z, LAUNCHER_ANGLE);
    }

    /**
     * Gets the launch solution for the current robot pose and velocity
     *
     * @param poseGetter PoseGetter to get pose and velocity from
     * @return LaunchSolution containing launch parameters, or null if no solution exists
     */
    public static @Nullable LaunchSolution getLaunchSolution(PoseGetter poseGetter, Color color) {
        Pose pose = poseGetter.pose();
        return pose == null ? null : getLaunchSolution(pose, poseGetter.vel(), color);
    }


    /**
     * Solves for the launch speed, angle, and time of flight given the robot's position and
     * velocity and a target position
     *
     * @param xr    Robot x (in)
     * @param yr    Robot y (in)
     * @param zr    Robot z (in)
     * @param vx    Robot x velocity (in / s)
     * @param vy    Robot y velocity (in / s)
     * @param xt    Target x (in)
     * @param yt    Target y (in)
     * @param zt    Target z (in)
     * @param theta Robot angle (radians; launch angle with ground)
     * @return speed, angle, and time of flight of launch in a LaunchSolution object or null if shot
     * is not possible
     */
    public static @Nullable LaunchSolution solveLaunch(
            double xr, double yr, double zr, // Robot position
            double vx, double vy, // Robot x-y velocities (vz = 0)
            double xt, double yt, double zt, // Target position
            double theta // Launch angle measured from x-y plane
    ) {
        // Position deltas between robot and target
        double dx = xt - xr;
        double dy = yt - yr;
        double dz = zt - zr;

        // Precomputing tangent functions of theta
        double tanTheta = Math.tan(theta);
        double A = tanTheta * tanTheta;

        // Variables for clarity
        double C2 = vx * vx + vy * vy;
        double C0 = dx * dx + dy * dy;
        double S = dx * vx + dy * vy;

        // Quartic coefficients of at^4 + bt^2 + ct + d
        double a = g * g;
        double b = g * dz - A * C2;
        double c = 8 * A * S;
        double d = 4 * (dz * dz - A * C0);

        // Solve for positive root of quartic
        double t = findPositiveRoot(a, b, c, d);
        if (t <= 0 || Double.isNaN(t)) return null;

        // Compute horizontal velocity of the projectile
        double ux = (dx / t) - vx;
        double uy = (dy / t) - vy;

        // Launch speed magnitude
        double w = Math.sqrt(ux * ux + uy * uy) / Math.cos(theta);
        // Horizontal launch angle phi (atan2 gives correct quadrant)
        double phi = Math.atan2(uy, ux);

        return new LaunchSolution(w, phi, t);
    }

    /**
     * Finds the lowest positive real root of a quartic given the coefficient of x^3 is 0; returns
     * -1 if there is no such root
     *
     * @param a Coefficient of first quartic term (a * x^4)
     * @param b Coefficient of third quartic term (b * x^2)
     * @param c Coefficient of fourth quartic term (c * x)
     * @param d Coefficient of fifth quartic term (d)
     * @return Lowest positive real root, or negative one if there is no real root
     */
    public static double findPositiveRoot(double a, double b, double c, double d) {
        double discriminant = b * b - 4 * a * d;
        if (discriminant < 0) return -1;
        double t = sqrt((-b + sqrt(discriminant)) / (2 * a));
        for (int i = 0; i < 10; i++)
            t -= solveQuartic(t, a, b, c, d) / quarticDerivative(t, a, b, c);
        return abs(solveQuartic(t, a, b, c, d)) > 1 ? -1 : t;
    }

    /**
     * Evaluates the quartic polynomial at the given value.
     *
     * @param t Value at which to evaluate the polynomial
     * @param a Coefficient of t^4 term
     * @param b Coefficient of t^2 term
     * @param c Coefficient of t term
     * @param d Constant term
     * @return Result of evaluating the polynomial
     */
    public static double solveQuartic(double t, double a, double b, double c, double d) {
        return (a * t * t * t * t) + (b * t * t) + (c * t) + d;
    }

    /**
     * Calculates the derivative of the quartic polynomial.
     *
     * @param t Value at which to evaluate the derivative
     * @param a Coefficient of t^4 term
     * @param b Coefficient of t^2 term
     * @param c Coefficient of t term
     * @return Result of evaluating the derivative
     */
    public static double quarticDerivative(double t, double a, double b, double c) {
        return (4 * a * t * t * t) + (2 * b * t) + c;
    }
}

