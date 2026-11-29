package org.firstinspires.ftc.teamcode.teleops.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp
public class TeleOp_Josiah extends OpMode {
    DcMotorEx rightFront, leftFront, rightBack, leftBack;

    @Override
    public void init() {
        DcMotorEx leftFront = hardwareMap.get(DcMotorEx.class, "leftFront");
        DcMotorEx rightFront = hardwareMap.get(DcMotorEx.class, "rightFront");
        DcMotorEx rightBack = hardwareMap.get(DcMotorEx.class, "rightBack");
        DcMotorEx leftBack = hardwareMap.get(DcMotorEx.class, "leftBack");

        telemetry.addLine("I eat Televisons for breakfast");
        telemetry.addLine("I eat Televisons for breakfast");
        telemetry.addLine("I eat Televisons for breakfast");
        telemetry.addData("TV's are edible",3.1415926535);
        telemetry.addData("degrees", leftFront.getPower());
        telemetry.update();
    }

    @Override
    public void start() {
        rightFront.setPower(0.67);
    }

    @Override
    public void loop() {

    }
}
