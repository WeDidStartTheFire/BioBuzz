package org.firstinspires.ftc.teamcode.teleops.debug;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.MatchContext;
import org.firstinspires.ftc.teamcode.constants.LaunchConstants;
import org.firstinspires.ftc.teamcode.enums.Color;
import org.firstinspires.ftc.teamcode.enums.Robots;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.utils.Configuration;
import org.firstinspires.ftc.teamcode.utils.TelemetryUtils;

@TeleOp(name = "Read Configuration", group = "Test")
public class TeleOp_Configuration_Read extends OpMode {
    private Robot robot;
    private TelemetryUtils tm;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, telemetry, new MatchContext(MatchContext.Mode.TELEOP, Color.BLUE));
        tm = robot.tm();

        tm.print(LaunchConstants.LAUNCHER_HEIGHT, TelemetryUtils.PrintLevel.INFO);
        Configuration.CURRENT_ROBOT = Robots.B;
        tm.print(LaunchConstants.LAUNCHER_HEIGHT, TelemetryUtils.PrintLevel.INFO);
        Configuration.CURRENT_ROBOT = Robots.C;
        tm.print(LaunchConstants.LAUNCHER_HEIGHT, TelemetryUtils.PrintLevel.INFO);

        stop();
    }

    @Override
    public void loop() {

    }
}
