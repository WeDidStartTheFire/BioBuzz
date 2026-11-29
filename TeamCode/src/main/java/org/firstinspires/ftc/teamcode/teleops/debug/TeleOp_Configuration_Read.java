package org.firstinspires.ftc.teamcode.teleops.debug;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.MatchContext;
import org.firstinspires.ftc.teamcode.enums.Color;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.utils.Configuration;
import org.firstinspires.ftc.teamcode.utils.TelemetryUtils;

import java.io.File;
import java.util.ArrayList;
import java.util.List;

@TeleOp(name = "Read Configuration", group = "Test")
public class TeleOp_Configuration_Read extends OpMode {

    private Configuration config;
    private Robot robot;
    private TelemetryUtils tm;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, telemetry, new MatchContext(MatchContext.Mode.TELEOP, Color.BLUE));
        tm = robot.tm();
        File dir = new File(hardwareMap.appContext.getFilesDir().toURI());
        File file = new File(dir, "bot_config.txt");
        config = new Configuration(tm, dir, file);

        config.createConfig(new ArrayList<>(List.of(
                "Hello",
                "World!",
                "22"
        )));

        if (config.read() != null) {
            for (Object line : config.read()) {
                tm.print(line.toString(), TelemetryUtils.PrintLevel.INFO);
            }
        }

        stop();
    }

    @Override
    public void loop() {

    }
}
