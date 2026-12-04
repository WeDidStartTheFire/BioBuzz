package org.firstinspires.ftc.teamcode.autos;

import androidx.annotation.Nullable;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.utils.TelemetryUtils;

import java.util.HashMap;
import java.util.Objects;

public class AutoStatesV2 {
    public int currentState = BaseStates.IDLE.getID();

    private final Robot robot;
    private final TelemetryUtils tm;

    public enum BaseStates {
        IDLE(0),
        SHOOT(1),
        INTAKE(2);

        public final int id;

        BaseStates(int id) {
            this.id = id;
        }

        public int getID() {
            return id;
        }
    }

    HashMap<Integer, Runnable> stateMap = new HashMap<>();

    public AutoStatesV2(Robot robot, @Nullable HashMap<Integer, Runnable> customStateMap, TelemetryUtils tm) {
        this.tm = tm;
        if (customStateMap != null) stateMap.putAll(customStateMap);
        this.robot = robot;
    }

    private Runnable intake() {
        return () -> robot.intake.setBehavior(Intake.Behavior.INTAKE);
    }

    private Runnable shoot() {
        return robot.launcher::spin;
    }

    private Runnable idle() {
        return () -> {
            robot.launcher.stop();
            robot.intake.setBehavior(Intake.Behavior.OFF);
        };
    }

    public void appendBaseStates() {
        for (BaseStates state : BaseStates.values()) {
            switch (state) {
                case IDLE:
                    stateMap.put(state.getID(), idle());
                    break;
                case SHOOT:
                    stateMap.put(state.getID(), shoot());
                    break;
                case INTAKE:
                    stateMap.put(state.getID(), intake());
                    break;
            }
        }
    }

    public Command setCurrentState(Integer state) {
        return Command.build()
                .setStart(() -> currentState = state)
                .setDone(() -> Objects.equals(currentState, state));
    }

    public Command update() {
        return Command.build()
                .setExecute(() -> {
                    if (stateMap.containsKey(currentState)) {
                        if (stateMap.get(currentState) != null) {
                            stateMap.get(currentState).run();
                        }
                    }
                });
    }
}
