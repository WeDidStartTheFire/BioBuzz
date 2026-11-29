//package org.firstinspires.ftc.teamcode.autos.primary;
//
//import com.pedropathing.api.Paths;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.ivy.Command;
//import com.pedropathing.math.Pose;
//import com.pedropathing.paths.Path;
//import com.pedropathing.utils.Timer;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//
//import org.firstinspires.ftc.teamcode.autos.BaseAuto2;
//import org.firstinspires.ftc.teamcode.autos.paths.Paths_Ball_Pickup;
//import org.firstinspires.ftc.teamcode.enums.Color;
//import org.firstinspires.ftc.teamcode.hivevision.CVPathGen;
//import org.firstinspires.ftc.teamcode.robot.Robot;
//
//import static com.pedropathing.ivy.groups.Groups.sequential;
//import static com.pedropathing.paths.interpolator.Interpolator.linear;
//
//import java.util.concurrent.atomic.AtomicBoolean;
//
//@Autonomous(name = "Red " + Auto_Ball_Pickup.baseName, group = Auto_Ball_Pickup.group)
//public class Auto_Ball_Pickup extends BaseAuto2<Paths_Ball_Pickup> {
//
//    public static final String baseName = "Ball Pickup";
//    public static final String group = "A";
//    public final Color color = Color.RED;
//    CVPathGen cvPathGen;
//
//    @Override
//    protected void onInit() {
//        cvPathGen = new CVPathGen(robot.hardwareMap, follower, true, telemetry);
//    }
//
//    private static Command wait(int time, Timer timer) {
//        return Command.build()
//                .setStart(timer::reset)
//                .setDone(() -> timer.seconds() >= time);
//    }
//
//    private static Command searchForBalls(CVPathGen pathGen, Follower follower) {
//        AtomicBoolean finished = new AtomicBoolean(false);
//
//        return Command.build()
//                .setStart(() -> {
//                })
//                .setExecute(() -> {
//                    if (pathGen.getBalls(false).isEmpty()) {
//                        if (!follower.isBusy()) {
//                            Path path1 = Paths.line(follower.pose(),new Pose(
//                                    follower.pose().x() + 0.000001,
//                                    follower.pose().y(),
//                                    follower.pose().heading()
//                            ))
//                            .linear(follower.pose().heading(), follower.pose().heading() + 45);
//                            follower.follow(path1);
//                        }
//                    } else {
//
//                        follower.follow(pathGen.pathGen());
//                        finished.set(true);
//                    }
//                })
//                .setDone(finished::get)
//                .setEnd(endCondition -> {
//
//                });
//    }
//
//    @Override
//    protected Command getAutoRoutine() {
//        return sequential(
//                searchForBalls(cvPathGen, follower),
//                searchForBalls(cvPathGen, follower)
//        );
//    }
//
//    @Override
//    protected void configure() {
//        super.configure(Paths_Ball_Pickup.class, color, baseName);
//    }
//}
