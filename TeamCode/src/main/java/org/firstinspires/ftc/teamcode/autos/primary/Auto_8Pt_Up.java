package org.firstinspires.ftc.teamcode.autos.primary;

import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.autos.BaseAuto2;
import org.firstinspires.ftc.teamcode.autos.paths.Paths_8Pt_Up;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.utils.Utils;

public abstract class Auto_8Pt_Up extends BaseAuto2<Paths_8Pt_Up> {
    public static final String baseName = "8 Points Up";
    public static final String group = "A";
    protected final Class<Paths_8Pt_Up> autoPathsClass = Paths_8Pt_Up.class;

    @Override
    protected Command getAutoRoutine() {
        Utils utils = new Utils();
        return sequential(
                robot.launcher.shoot(),
                robot.intake.setIntake(Intake.Behavior.INTAKE),
                utils.delay(3),
                robot.launcher.stopSpinning(),
                robot.intake.setIntake(Intake.Behavior.OFF),
                follow(follower, paths.path1())
        );
    }
}
