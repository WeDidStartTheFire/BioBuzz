package org.firstinspires.ftc.teamcode.constants;

import static java.lang.Math.toRadians;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.pedro.controllers.PIDFCoefficients;
import org.firstinspires.ftc.teamcode.utils.Configuration;

@SuppressWarnings("CanBeFinal")
@Configurable
public class LaunchConstants {
    public static final double LAUNCHER_HEIGHT = Configuration.get(15.5, 20, 10);
    public static final double LAUNCHER_ANGLE = Configuration.get(toRadians(50), toRadians(45), toRadians(60));
    public static double LAUNCHER_VEL = 1000;
    public static PIDFCoefficients launcherPIDF = new PIDFCoefficients(.003, 0, 0, .00055);
    public static com.qualcomm.robotcore.hardware.PIDFCoefficients launcherReversePIDF =
            new com.qualcomm.robotcore.hardware.PIDFCoefficients(80, 0, 0, 20);
    public static double BALL_VEL_TO_MOTOR_VEL_COEFF = 6.9138124144;
    public static double BALL_VEL_TO_MOTOR_VEL_CONST = 165.6416017921;
}
