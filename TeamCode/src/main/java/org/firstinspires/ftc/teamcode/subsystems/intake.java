package org.firstinspires.ftc.teamcode.subsystems;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robotConstants;

public class intake {
    private DcMotor roller;
    private CRServo leftServo, rightServo;
    private double power;

    public void init(HardwareMap hw) {
        roller     = hw.get(DcMotor.class, robotConstants.INTAKE_MOTOR);
        leftServo  = hw.get(CRServo.class, robotConstants.LEFT_INTAKE_SERVO);
        rightServo = hw.get(CRServo.class, robotConstants.RIGHT_INTAKE_SERVO);

        roller.setZeroPowerBehavior(BRAKE);
        // mirror the right servo so both pull elements inward
        rightServo.setDirection(DcMotorSimple.Direction.REVERSE);

        setPower(0);
    }

    public void setPower(double p) {
        power = Range.clip(p, -1.0, 1.0);
        roller.setPower(power);
        leftServo.setPower(power);
        rightServo.setPower(power);
    }


    public void stop() {
        setPower(0);
    }

    public void addTelemetry(Telemetry t) {
        t.addData("Intake", "%.2f", power);
        t.addData("some rand valirabel", roller.getPowerFloat());
        t.addData("Power", roller.getPower());
    }
}
