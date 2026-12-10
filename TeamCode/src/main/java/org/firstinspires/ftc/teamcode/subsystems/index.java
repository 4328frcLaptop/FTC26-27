package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robotConstants;

/** the index (windmill) servo that moves balls toward the launcher */
public class index {
    private CRServo servo;
    private double power;

    public void init(HardwareMap hw) {
        servo = hw.get(CRServo.class, robotConstants.FEEDER_SERVO);
        servo.setDirection(DcMotorSimple.Direction.REVERSE);   // same as the old feeder setup
        spin(0);
    }

    /** @param direction +1 spins toward the launcher, -1 spins away from it, 0 stops */
    public void spin(double direction) {
        power = Math.signum(direction) * robotConstants.FEEDER_POWER;
        servo.setPower(power);
    }

    public void stop() {
        spin(0);
    }

    public void addTelemetry(Telemetry t) {
        t.addData("Index", "%.2f", power);
    }
}
