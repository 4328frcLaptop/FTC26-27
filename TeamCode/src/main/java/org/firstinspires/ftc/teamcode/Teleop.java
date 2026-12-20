package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain;


@TeleOp(name = "Mec BioBuzz StarterBot Teleop", group = "StarterBot")
public class Teleop extends OpMode {

    private final drivetrain drivetrain = new drivetrain();
    private boolean slowMode = false;

    @Override
    public void init() {
        drivetrain.init(hardwareMap,telemetry);
        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void loop() {
        if(gamepad1.squareWasPressed()) slowMode=!slowMode;
        double speedMul=slowMode?0.5:1;
        telemetry.addData("Speed",speedMul);

        drivetrain.drive(-gamepad1.left_stick_y*speedMul,
                gamepad1.left_stick_x*speedMul,
                gamepad1.right_stick_x*speedMul);

        if(gamepad1.circleWasPressed()) drivetrain.turn(180);
    }
    @Override
    public void stop() {
        drivetrain.stop();
    }

}