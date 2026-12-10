package org.firstinspires.ftc.teamcode.subsystems;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.robotConstants;

// mecanum drivetrain; inputs are robot-relative, each in [-1, 1]
public class drivetrain {
    private DcMotor leftFront, rightFront, leftBack, rightBack;
    private double lfPower, rfPower, lbPower, rbPower;

    // mecanum rollers slip more sideways than forward; tune this on the field
    private static final double STRAFE_CORRECTION = 1.1;

    // IMU (only set up by initImu(), which autonomous calls)
    private IMU imu;

    // jitter state
    private boolean jittering = false;
    private boolean jitterClockwise = true;
    private final ElapsedTime jitterTimer = new ElapsedTime();

    // 180 snap state
    private boolean snapping = false;
    private double snapTarget;   // radians, normalized to [-pi, pi]
    private final ElapsedTime snapTimer = new ElapsedTime();

    public void init(HardwareMap hw) {
        leftFront  = hw.get(DcMotor.class, robotConstants.LEFT_FRONT);
        rightFront = hw.get(DcMotor.class, robotConstants.RIGHT_FRONT);
        leftBack   = hw.get(DcMotor.class, robotConstants.LEFT_BACK);
        rightBack  = hw.get(DcMotor.class, robotConstants.RIGHT_BACK);

        leftFront.setDirection(DcMotor.Direction.REVERSE);
        rightFront.setDirection(DcMotor.Direction.FORWARD);
        leftBack.setDirection(DcMotor.Direction.REVERSE);
        rightBack.setDirection(DcMotor.Direction.FORWARD);

        leftFront.setZeroPowerBehavior(BRAKE);
        rightFront.setZeroPowerBehavior(BRAKE);
        leftBack.setZeroPowerBehavior(BRAKE);
        rightBack.setZeroPowerBehavior(BRAKE);

        // no velocity PID on the drive motors; encoder positions can still be read
        leftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** set up the IMU for turns; call once from autonomous (teleop does not need it) */
    public void initImu(HardwareMap hw) {
        imu = hw.get(IMU.class, robotConstants.IMU_NAME);
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                robotConstants.HUB_LOGO_DIRECTION, robotConstants.HUB_USB_DIRECTION)));
        imu.resetYaw();
    }

    /** heading in radians, counter-clockwise positive, 0 at the start of autonomous */
    public double getHeading() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    /** turn rate in radians/sec, counter-clockwise positive */
    public double getYawRate() {
        return imu.getRobotAngularVelocity(AngleUnit.RADIANS).zRotationRate;
    }

    /** zero the drive encoders so getForwardInches() and getStrafeInches() start from 0 */
    public void resetEncoders() {
        DcMotor[] motors = {leftFront, rightFront, leftBack, rightBack};
        for (DcMotor m : motors) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    /** distance driven forward since resetEncoders(), averaged over all four wheels */
    public double getForwardInches() {
        double ticks = (leftFront.getCurrentPosition() + rightFront.getCurrentPosition()
                + leftBack.getCurrentPosition() + rightBack.getCurrentPosition()) / 4.0;
        return ticks / robotConstants.DRIVE_TICKS_PER_INCH;
    }

    /** distance strafed (either direction) since resetEncoders() */
    public double getStrafeInches() {
        // wheels spin in opposite directions when strafing, so average the magnitudes
        double ticks = (Math.abs(leftFront.getCurrentPosition())
                + Math.abs(rightFront.getCurrentPosition())
                + Math.abs(leftBack.getCurrentPosition())
                + Math.abs(rightBack.getCurrentPosition())) / 4.0;
        return ticks / robotConstants.DRIVE_TICKS_PER_INCH / STRAFE_CORRECTION;
    }

    /** start a fast 180 degree turn from the current heading; driver translation still works */
    public void startSnap180() {
        snapTarget = AngleUnit.normalizeRadians(getHeading() + Math.PI);
        snapTimer.reset();
        snapping = true;
    }

    public void cancelSnap() {
        snapping = false;
    }

    public boolean isSnapping() {
        return snapping;
    }

    /** @param forward + is forward, @param strafe + is right, @param rotate + is clockwise */
    public void drive(double forward, double strafe, double rotate) {
        // while snapping, a PD controller on heading error overrides the rotate input
        if (snapping) {
            double error = AngleUnit.normalizeRadians(snapTarget - getHeading());
            double omega = getYawRate();
            boolean settled = Math.abs(error) < robotConstants.SNAP_TOL_RAD
                    && Math.abs(omega) < robotConstants.SNAP_RATE_TOL;
            if (settled || snapTimer.seconds() > robotConstants.SNAP_TIMEOUT_S) {
                snapping = false;
            } else {
                double power = Range.clip(
                        robotConstants.SNAP_KP * error - robotConstants.SNAP_KD * omega,
                        -robotConstants.SNAP_MAX_POWER, robotConstants.SNAP_MAX_POWER);
                // keep a minimum power so it doesn't stall just short of the target
                if (Math.abs(error) >= robotConstants.SNAP_TOL_RAD
                        && Math.abs(power) < robotConstants.SNAP_MIN_POWER) {
                    power = Math.signum(error) * robotConstants.SNAP_MIN_POWER;
                }
                // IMU heading is counter-clockwise positive but rotate is clockwise positive
                rotate = -power;
                // the turn gets priority: shrink driver translation so it can't dilute the rotation
                double room = 1.0 - Math.abs(rotate);
                forward *= room;
                strafe *= room;
            }
        }

        lfPower = forward + strafe + rotate;
        rfPower = forward - strafe - rotate;
        lbPower = forward - strafe + rotate;
        rbPower = forward + strafe - rotate;

        // scale all four down together if any exceeds 1.0 so the direction is preserved
        double max = Math.max(1.0,
                Math.max(Math.max(Math.abs(lfPower), Math.abs(rfPower)),
                        Math.max(Math.abs(lbPower), Math.abs(rbPower))));
        lfPower /= max;
        rfPower /= max;
        lbPower /= max;
        rbPower /= max;

        leftFront.setPower(lfPower);
        rightFront.setPower(rfPower);
        leftBack.setPower(lbPower);
        rightBack.setPower(rbPower);
    }

    /**
     * rotate left and right rapidly in place to shake stuck balls loose.
     * call every loop while the jitter button is held; call endJitter() when it is not.
     * the first call starts with a clockwise kick, so it begins immediately.
     */
    public void jitter() {
        if (!jittering) {
            jittering = true;
            jitterClockwise = true;
            jitterTimer.reset();
        } else if (jitterTimer.seconds() >= robotConstants.JITTER_HALF_PERIOD_S) {
            // flip direction once per elapsed half-period. flipping (instead of reading the
            // clock) means it always alternates, even when loop times don't line up with the
            // jitter rate, so it can never get stuck turning one way
            jitterClockwise = !jitterClockwise;
            jitterTimer.reset();
        }
        drive(0, 0, jitterClockwise ? robotConstants.JITTER_POWER : -robotConstants.JITTER_POWER);
    }

    /** call every loop the jitter button is NOT held, so the next press restarts the pattern */
    public void endJitter() {
        jittering = false;
    }

    public boolean isJittering() {
        return jittering;
    }

    public void stop() {
        jittering = false;
        snapping = false;
        drive(0, 0, 0);
    }

    public void addTelemetry(Telemetry t) {
        t.addData("Drive LF/RF", "%.2f / %.2f", lfPower, rfPower);
        t.addData("Drive LB/RB", "%.2f / %.2f", lbPower, rbPower);
        t.addData("Jittering", jittering);
        t.addData("Snapping", snapping);
        if (imu != null) {
            t.addData("Heading (deg)", "%.1f", Math.toDegrees(getHeading()));
        }
    }
}