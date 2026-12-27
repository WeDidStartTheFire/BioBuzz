package org.firstinspires.ftc.teamcode.constants;

import static java.lang.Math.toRadians;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.pedro.controllers.PIDFCoefficients;

@SuppressWarnings("CanBeFinal")
@Configurable
public class LaunchConstants {
    public static final double LAUNCHER_HEIGHT = 12.25;
    public static final double LAUNCHER_ANGLE = toRadians(76.25); // Angle from the horizontal
    public static double LAUNCHER_VEL = 1200;
    public static PIDFCoefficients launcherPIDF = new PIDFCoefficients(.02, 0, 0, .0005035);
    public static com.qualcomm.robotcore.hardware.PIDFCoefficients launcherReversePIDF =
            new com.qualcomm.robotcore.hardware.PIDFCoefficients(80, 0, 0, 20);
    public static Position BLUE_AUDIENCE_TARGET = new Position(DistanceUnit.INCH, 84, 55, 60, 0);
    // 20from middle 12.5 too
    public static Position RED_AUDIENCE_TARGET = new Position(DistanceUnit.INCH, 57.5, 55, 60, 0);
    public static Position BLUE_STAGE_TARGET = new Position(DistanceUnit.INCH, 84, 89, 60, 0);
    public static Position RED_STAGE_TARGET = new Position(DistanceUnit.INCH, 57.5, 89, 60, 0);
    public static double BALL_VEL_TO_MOTOR_VEL_COEFF = 5.6;
    public static double BALL_VEL_TO_MOTOR_VEL_CONST = 98;
}
