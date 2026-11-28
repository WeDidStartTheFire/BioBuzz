package org.firstinspires.ftc.teamcode.teleops.debug;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.utils.Configuration;
import org.firstinspires.ftc.teamcode.utils.TelemetryUtils;

@TeleOp(name = "Read Configuration", group = "Test")
public class TeleOp_Configuration_Read extends OpMode {

    private Configuration config;
    private Robot robot;
    private TelemetryUtils tm;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, telemetry, null);
        tm = robot.tm();
        config = new Configuration(tm);

        if (config.read() != null) {
            for (String line : config.read()) {
                tm.print(line, TelemetryUtils.PrintLevel.INFO);
            }
        }

        stop();
    }

    @Override
    public void loop() {

    }
}
