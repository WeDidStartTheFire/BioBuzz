package org.firstinspires.ftc.teamcode.teleops;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.TelemetryUtils;
import org.firstinspires.ftc.teamcode.controllers.TeleOpController;
import org.firstinspires.ftc.teamcode.robot.Claw;
import org.firstinspires.ftc.teamcode.robot.Lift;
import org.firstinspires.ftc.teamcode.robot.Robot;

@TeleOp(name = "TeleOp_Lift", group = "A")
@Configurable
public class TeleOp_Lift extends OpMode {

    private TeleOpController teleop;
    private TelemetryUtils tm;
    private Robot robot;
    private Lift lift;
    private Claw claw;
    public static double LIFT_MOVE_UP_POWER = 0.7;
    public static double LIFT_MOVE_DOWN_POWER = -0.6;
    public static double LIFT_IDLE_POWER = 0.1;

    enum State {
        UP,
        DOWN,
        IDLE
    }

    State currentState;

    private void updateStates() {
        switch (currentState) {
            case UP:
                lift.setLiftMotorPower(LIFT_MOVE_UP_POWER);
                break;
            case DOWN:
                lift.setLiftMotorPower(LIFT_MOVE_DOWN_POWER);
                break;
            case IDLE:
                lift.setLiftMotorPower(LIFT_IDLE_POWER);
                break;
        }
    }

    @Override
    public void init() {
        robot = new Robot(hardwareMap, telemetry, false);
        tm = robot.drivetrain.tm;
        teleop = new TeleOpController(robot, gamepad1, gamepad2);
        lift = new Lift(hardwareMap, tm);
        claw = new Claw(hardwareMap, tm);
        currentState = State.IDLE;
    }

    @Override
    public void loop() {
        robot.initBulkCache();
        robot.updateBulkCache();
        teleop.drivetrainLogic(false, 0.5);
        if (gamepad1.dpadUpWasPressed()) {
            currentState = State.UP;
        } else if (gamepad1.dpadUpWasReleased()) {
            currentState = State.IDLE;
        } else if (gamepad1.dpadDownWasPressed()) {
            currentState = State.DOWN;
        } else if (gamepad1.dpadDownWasReleased()) {
            currentState = State.IDLE;
        }
        if (gamepad1.yWasPressed()) {
            claw.toggleClaw();
        }
        updateStates();
        tm.update();
    }
}
