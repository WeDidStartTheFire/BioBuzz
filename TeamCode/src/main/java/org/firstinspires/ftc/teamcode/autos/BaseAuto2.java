package org.firstinspires.ftc.teamcode.autos;

import static org.firstinspires.ftc.teamcode.MatchContext.Mode.AUTO;
import static org.firstinspires.ftc.teamcode.utils.TelemetryUtils.PrintLevel.DEBUG;
import static org.firstinspires.ftc.teamcode.utils.TelemetryUtils.PrintLevel.INFO;
import static org.firstinspires.ftc.teamcode.utils.TelemetryUtils.PrintLevel.VERBOSE;
import static org.firstinspires.ftc.teamcode.utils.Utils.saveOdometryPosition;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.MatchContext;
import org.firstinspires.ftc.teamcode.autos.paths.AutoPaths;
import org.firstinspires.ftc.teamcode.controllers.IntakeController;
import org.firstinspires.ftc.teamcode.enums.Color;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.utils.TelemetryUtils;

import java.util.HashMap;

public abstract class BaseAuto2<T extends AutoPaths> extends OpMode {
    protected Robot robot;
    protected Follower follower;
    public AutoStatesV2 autoStates;
    private IntakeController intakeController;
    protected Pose shootPose;
    protected TelemetryUtils tm;
    private Color color;
    private String name;
    private double lastUpdateTime = 0;
    private int totalMs = 0;
    private int totalUpdates = 0;
    private HashMap<Integer, Runnable> customStateMap;
    protected T paths;

    protected abstract Command getAutoRoutine();

    protected abstract void configure();

    /**
     * Configures the auto variables
     *
     * @param pathsClass {@link AutoPaths} class to reference for path information
     * @param color      Autonomous color {@link Color}
     * @param name       Name of the auto
     * @see configure()
     */
    protected void configure(Class<T> pathsClass, Color color, String name, HashMap<Integer, Runnable> customStateMap) {
        configure(pathsClass, color, name, true, customStateMap);
    }

    /**
     * Configures the auto variables
     *
     * @param pathsClass     {@link AutoPaths} class to reference for path information
     * @param color          Autonomous color {@link Color}
     * @param name           Name of the auto
     * @param addColorToName Whether to add the color to the name. If true, the color will be
     *                       prepended to the name (e.g. "Auto" -> "🟥Red🟥 Auto").
     * @see configure()
     */
    protected void configure(Class<T> pathsClass, Color color, String name,
                             boolean addColorToName, HashMap<Integer, Runnable> customStateMap) {
        this.paths = AutoPaths.get(pathsClass, color);
        this.color = color;
        this.name = addColorToName ? color + name : name;
        this.customStateMap = customStateMap;
    }

    /**
     * Runs once at the start of the OpMode after initialization
     */
    protected void onInit() {
    }

    /**
     * Runs once at the start of the OpMode after start button press and before {@link loop()} and
     * {@link onLoop()} begins running
     */
    protected void onStart() {
    }

    /**
     * Runs once every loop after bulk cache and drivetrain updated and before all other updates
     */
    protected void onLoop() {
    }

    /**
     * Runs once at the end of the OpMode
     */
    protected void onStop() {
    }

    @Override
    public final void init() {
        configure();
        robot = new Robot(hardwareMap, telemetry, new MatchContext(AUTO, color));
        autoStates = new AutoStatesV2(robot, customStateMap, robot.tm());
        follower = robot.drivetrain.follower;
        follower.setPose(paths.start());
        tm = robot.tm();
        intakeController = new IntakeController(robot.intake, tm);
        tm.print(name + " auto initialized", INFO);
        tm.update();
        robot.initBulkCache();
        Scheduler.reset();
        onInit();
    }

    @Override
    public final void start() {
        follower.setPose(paths.start());
        robot.limelight.start();
        robot.turret.setTarget(Turret.Target.GOAL);
        Scheduler.schedule(getAutoRoutine());
        onStart();
    }

    @Override
    public final void loop() {
        onLoop();
        Scheduler.execute();

        robot.readSensors();
        robot.think();
        robot.update();

        tm.drawRobot(follower);
        tm.print("Is Follower Busy", follower.isBusy(), INFO);
        tm.print("Is Follower Idle", follower.idle(), INFO);
        tm.print("Is Follower Following", follower.following(), INFO);
        tm.print("Is Follower Holding", follower.holding(), INFO);
        tm.print("Intake State", intakeController.getState(), INFO);
        Pose pose = robot.drivetrain.pose();
        if (pose != null) tm.print(pose, DEBUG);
        tm.print("Motor Goal Vel", robot.launcher.getGoalVel(shootPose, null), VERBOSE);
        tm.print("Launcher Vel", robot.launcher.getCachedVel(), VERBOSE);
        double t = getRuntime();
        if (lastUpdateTime != 0) {
            int ms = (int) ((t - lastUpdateTime) * 1000);
            totalMs += ms;
            totalUpdates++;
            tm.print("dt (ms)", ms, VERBOSE);
            tm.print("avg dt (ms)", totalMs / totalUpdates, VERBOSE);
        }
        lastUpdateTime = t;
        tm.updateOnlyPanels(5);
    }

    @Override
    public final void stop() {
        Scheduler.reset();
        robot.drivetrain.update();
        follower.stop();
        Pose pose = robot.drivetrain.pose();
        if (pose != null) saveOdometryPosition(pose);
        intakeController.stop();
        robot.limelight.stop();
        tm.showLogs();
        tm.forceUpdate();
        onStop();
    }
}
