package org.firstinspires.ftc.teamcode.teleops.debug;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.MatchContext;
import org.firstinspires.ftc.teamcode.enums.Color;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.utils.Configuration;
import org.firstinspires.ftc.teamcode.utils.TelemetryUtils;

import java.util.Objects;

@TeleOp(name = "Read Configuration", group = "Test")
public class TeleOp_Configuration_Read extends OpMode {
    private Robot robot;
    private TelemetryUtils tm;
    private Configuration config;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, telemetry, new MatchContext(MatchContext.Mode.TELEOP, Color.BLUE));
        tm = robot.tm();
        config = new Configuration(robot.tm());

        if (config.read() == null) {
            for (Object obj : Objects.requireNonNull(config.read())) {
                tm.print(obj.toString(), TelemetryUtils.PrintLevel.INFO);
            }
        }


        stop();
    }

    @Override
    public void loop() {

    }
}
