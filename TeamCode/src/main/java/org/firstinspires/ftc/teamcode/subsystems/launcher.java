package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robotConstants;

/**
 * closed-loop launcher flywheel, run as a small state machine:
 *
 *   IDLE --shoot--> SPINUP --at speed--> FEEDING
 *     ^                ^                    |
 *     |                +---speed drops------+
 *     +----------shoot released (from any)--+
 *
 * this class only runs the flywheel. the index servo is separate (see index.java);
 * callers should only run the index toward the launcher while isFeeding() is true.
 *
 * call update() exactly once per loop, in both teleop and auto
 */
public class launcher {
    public enum State { IDLE, SPINUP, FEEDING }

    private DcMotorEx wheel;
    private State state = State.IDLE;
    private final ElapsedTime spinupTimer = new ElapsedTime();

    public void init(HardwareMap hw) {
        wheel = hw.get(DcMotorEx.class, robotConstants.LAUNCHER_MOTOR);

        wheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        wheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(robotConstants.LAUNCHER_P, robotConstants.LAUNCHER_I,
                                     robotConstants.LAUNCHER_D, robotConstants.LAUNCHER_F));
        state = State.IDLE;
    }

    /** @param shoot true while the driver (or auto) wants to launch */
    public void update(boolean shoot) {
        double velocity = wheel.getVelocity();
        State previous = state;

        // 1. decide the next state
        switch (state) {
            case IDLE:
                if (shoot) state = State.SPINUP;
                break;
            case SPINUP:
                if (!shoot) state = State.IDLE;
                else if (velocity >= robotConstants.LAUNCHER_READY_VELOCITY) state = State.FEEDING;
                break;
            case FEEDING:
                if (!shoot) state = State.IDLE;
                else if (velocity < robotConstants.LAUNCHER_DROP_VELOCITY) state = State.SPINUP;
                break;
        }
        if (state == State.SPINUP && previous != State.SPINUP) spinupTimer.reset();

        // 2. apply outputs for that state
        if (state == State.IDLE) {
            wheel.setVelocity(0);
        } else {
            wheel.setVelocity(robotConstants.LAUNCHER_TARGET_VELOCITY);
        }
    }

    /**
     * true when balls may be fed: the flywheel is at speed, or it has been spinning up
     * for longer than LAUNCHER_SPINUP_TIMEOUT_S (so the index is never blocked forever)
     */
    public boolean isFeeding() {
        return state == State.FEEDING
                || (state == State.SPINUP
                    && spinupTimer.seconds() > robotConstants.LAUNCHER_SPINUP_TIMEOUT_S);
    }

    public State getState() {
        return state;
    }

    public void stop() {
        state = State.IDLE;
        wheel.setVelocity(0);
    }

    public void addTelemetry(Telemetry t) {
        t.addData("Launcher state", state);
        t.addData("Launcher vel / target", "%.0f / %.0f",
                wheel.getVelocity(), robotConstants.LAUNCHER_TARGET_VELOCITY);
    }
}
