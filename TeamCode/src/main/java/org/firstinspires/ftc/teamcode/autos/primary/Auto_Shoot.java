package org.firstinspires.ftc.teamcode.autos.primary;

import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.ivy.Command;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.autos.BaseAuto2;
import org.firstinspires.ftc.teamcode.autos.paths.Paths_Shoot;
import org.firstinspires.ftc.teamcode.enums.Color;
import org.firstinspires.ftc.teamcode.robot.mechanisms.Intake;

@Autonomous(name = Auto_Shoot.name, group = "B")
public class Auto_Shoot extends BaseAuto2<Paths_Shoot> {

    private final Color color = Color.RED;
    public static final String name = "Shoot Auto";
    private final Class<Paths_Shoot> pathsClass = Paths_Shoot.class;
    private Timer timer;

    private Command wait(double amount) {
        return Command.build()
                .setStart(timer::reset)
                .setDone(() -> timer.seconds() >= amount);
    }

    private Command spin() {
        return Command.build()
                .setStart(timer::reset)
                .setExecute(() -> robot.launcher.spin())
                .setDone(() -> timer.seconds() >= 2)
                .setEnd((endCondition) -> robot.intake.setBehavior(Intake.Behavior.INTAKE));
    }

    private Command stopSpinning() {
        return Command.build()
                .setStart(() -> {
                    robot.launcher.stop();
                    robot.intake.setBehavior(Intake.Behavior.OFF);
                })
                .setDone(() -> true);
    }

    @Override
    protected Command getAutoRoutine() {
        return sequential(
                spin(),
                wait(3.0),
                stopSpinning(),
                follow(follower, paths.path1())
        );
    }

    @Override
    protected void configure() {
        super.configure(pathsClass, color, name, false);
        this.timer = new Timer();
    }
}
