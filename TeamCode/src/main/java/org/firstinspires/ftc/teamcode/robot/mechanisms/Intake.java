package org.firstinspires.ftc.teamcode.robot.mechanisms;

import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE;
import static org.firstinspires.ftc.teamcode.enums.Hardware.INTAKE_MOTOR;

import androidx.annotation.Nullable;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.robot.HardwareInitializer;
import org.firstinspires.ftc.teamcode.robot.Subsystem;
import org.firstinspires.ftc.teamcode.utils.TelemetryUtils;

public class Intake implements Subsystem {
    private final @Nullable DcMotorEx intakeMotor;
    private double power = 0;

    public enum Behavior {
        OFF, INTAKE, OUTTAKE
    }

    private Behavior behavior = Behavior.OFF;

    public Intake(HardwareMap hardwareMap, TelemetryUtils tm) {
        intakeMotor = HardwareInitializer.init(hardwareMap, tm, INTAKE_MOTOR);
        if (intakeMotor != null) intakeMotor.setDirection(REVERSE);
    }

    public void setBehavior(Behavior behavior) {
        this.behavior = behavior;
    }

    @Override
    public void readSensors() {

    }

    @Override
    public void think() {
        switch (behavior) {
            case OFF:
                power = 0;
                break;
            case INTAKE:
                power = -1;
                break;
            case OUTTAKE:
                power = 1;
                break;
        }
    }

    @Override
    public void update() {
        if (intakeMotor != null) intakeMotor.setPower(power);
    }

    @Override
    public void stop() {
        behavior = Behavior.OFF;
        if (intakeMotor != null) intakeMotor.setPower(0);
    }

    public Command setIntake(Behavior behavior) {
        return Command.build()
                .setStart(() -> setBehavior(behavior))
                .setDone(() -> true);
    }
}
