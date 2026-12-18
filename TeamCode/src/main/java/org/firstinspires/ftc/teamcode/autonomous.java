package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.robotConstants;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.index;
import org.firstinspires.ftc.teamcode.subsystems.intake;
import org.firstinspires.ftc.teamcode.subsystems.launcher;

// AUTO BABYYYYYYY

//  soon to be deprecated, we WILL replace with uh pedro

@Autonomous(name = "autonomous", group = "StarterBot")
public class autonomous extends LinearOpMode {

    // tune ts bruh
    private static final double STRAFE_SECONDS = robotConstants.AUTO_INIT_DRIVE;  // how long to strafe right
    private static final double STRAFE_POWER = 1.0;    // 0 to 1
    private static final double PARK_INCHES = robotConstants.AUTO_DRIVE_INCHES;    // forward distance into park

    private final drivetrain drivetrain = new drivetrain();
    private final intake intake = new intake();
    private final launcher launcher = new launcher();
    private final index index = new index();
    private final ElapsedTime timer = new ElapsedTime();

    @Override
    public void runOpMode() {
        drivetrain.init(hardwareMap);
        drivetrain.initImu(hardwareMap);
        intake.init(hardwareMap);
        launcher.init(hardwareMap);
        index.init(hardwareMap);

        telemetry.addData("Status", "Ready");
        telemetry.update();
        waitForStart();

        // 1 drive forward to park
        driveForward(PARK_INCHES);

        // 2 strafe left
        strafeRightDistance(STRAFE_SECONDS);

        stopAll();
    }

    // strafe right for a set time

    private void strafeRightDistance(double inches) {
        drivetrain.resetEncoders();
        timer.reset();

        while (opModeIsActive()
                && drivetrain.getStrafeInches() < inches
                && timer.seconds() < 5.0) {   // safety timeout; raise for long strafes
            drivetrain.drive(0, STRAFE_POWER, 0);
            updateTelemetry("Strafing right");
        }

        drivetrain.stop();
        sleep(250); // let the robot settle
    }

    // drive straight forward the given distance, using the drive encoders,
    // slowing down near the end
    private void driveForward(double inches) {
        drivetrain.resetEncoders();

        timer.reset();
        while (opModeIsActive() && timer.seconds() < robotConstants.AUTO_DRIVE_TIMEOUT_S) {
            double remaining = inches - drivetrain.getForwardInches();
            if (remaining <= 0.25) break;   // close enough (quarter inch)
            double power = Range.clip(remaining * robotConstants.AUTO_DRIVE_SLOW_KP,
                    robotConstants.AUTO_DRIVE_MIN_POWER, robotConstants.AUTO_DRIVE_POWER);
            drivetrain.drive(power, 0, 0);
            updateTelemetry("Driving to park");
        }
        drivetrain.stop();
    }

    private void stopAll() {
        drivetrain.stop();
        intake.stop();
        launcher.stop();
        index.stop();
    }

    private void updateTelemetry(String step) {
        telemetry.addData("Step", step);
        telemetry.addData("Step time", "%.1f s", timer.seconds());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(drivetrain.getHeading()));
        telemetry.addData("Distance (in)", "%.1f", drivetrain.getForwardInches());
        launcher.addTelemetry(telemetry);
        telemetry.update();
    }
}