package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

public final class robotConstants {
    private robotConstants() {}

    // hardware names
    public static final String LEFT_FRONT  = "leftFrontDrive";
    public static final String RIGHT_FRONT = "rightFrontDrive";
    public static final String LEFT_BACK   = "leftBackDrive";
    public static final String RIGHT_BACK  = "rightBackDrive";
    public static final String INTAKE_MOTOR       = "intake";
    public static final String LEFT_INTAKE_SERVO  = "leftIntake";
    public static final String RIGHT_INTAKE_SERVO = "rightIntake";
    public static final String LAUNCHER_MOTOR     = "shooter";
    public static final String FEEDER_SERVO       = "index";   // the index (windmill) servo

    // launcher (velocities are encoder ticks/sec; RPM = ticks/sec / 28 * 60)
    // competition launcher values, do not change unless needed during comp
    // public static final double LAUNCHER_TARGET_VELOCITY = 1375; // ~4500 RPM
    // public static final double LAUNCHER_READY_VELOCITY  = 1275; // ~4286 RPM: index may feed at/above this
    // public static final double LAUNCHER_DROP_VELOCITY   = 1225; // ~3964 RPM: stop feeding below this
    public static final double LAUNCHER_TARGET_VELOCITY = 1750; // ~4500 RPM
    public static final double LAUNCHER_READY_VELOCITY  = 1650; // ~4286 RPM: index may feed at/above this
    public static final double LAUNCHER_DROP_VELOCITY   = 1600; // ~3964 RPM: stop feeding below this
                                                                // (gap vs READY prevents chatter)
    // if the flywheel has not reached READY this many seconds after R2 is pressed,
    // let the index start anyway (e.g. low battery)
    public static final double LAUNCHER_SPINUP_TIMEOUT_S = 1.0;

    // PIDF for velocity control; F ~= 32767 / (max ticks/sec at full power); tune P after F
    public static final double LAUNCHER_P = 40;
    public static final double LAUNCHER_I = 0;
    public static final double LAUNCHER_D = 0;
    public static final double LAUNCHER_F = 12.5;

    // index servo power; positive = toward the launcher; VERIFY DIRECTION on the robot
    // (if it spins the wrong way, flip the setDirection() line in index.java)
    public static final double FEEDER_POWER = 1.0;

    // drive
    public static final double SLOW_MODE_SCALE = 0.5;   // L3 toggles this; normal driving is 1.0

    // jitter (Square): robot rotates left/right rapidly to un-jam balls
    public static final double JITTER_HALF_PERIOD_S = 0.03;  // each left/right kick lasts this long (~16 shakes/sec)
    public static final double JITTER_POWER = 0.7;           // rotation power, 0..1

    // 180 snap (tap Circle; the M1 back button sends Circle by default). starting values, tune on the robot
    public static final double SNAP_KP        = 1.4;   // power per radian of heading error
    public static final double SNAP_KD        = 0.25;  // damping on turn rate (rad/s)
    public static final double SNAP_MAX_POWER = 0.8;   // top turning power
    public static final double SNAP_MIN_POWER = 0.12;  // enough to overcome friction near the target
    public static final double SNAP_TOL_RAD   = Math.toRadians(4);
    public static final double SNAP_RATE_TOL  = 1.0;   // rad/s counted as "settled"
    public static final double SNAP_TIMEOUT_S = 2.0;   // safety cutoff

    // Circle: tap = snap, hold = jitter + launch (rumbles while active)
    public static final double CIRCLE_HOLD_S    = 0.25;  // held at least this long counts as "hold"
    public static final int    RUMBLE_MS        = 300;   // length of each rumble pulse
    public static final double RUMBLE_REPEAT_S  = 0.2;   // how often the pulse is re-sent while held

    // controls
    public static final double TRIGGER_THRESHOLD = 0.5;  // L2/R2 count as "pressed" past this
    public static final double TRIANGLE_HOLD_S   = 1.0;  // hold Triangle this long to toggle auto index

    // drive encoders: goBILDA 19.2:1 motors (537.7 ticks per wheel turn), 140mm Mecanum wheels
    public static final double DRIVE_TICKS_PER_REV  = 537.7;
    public static final double WHEEL_DIAMETER_MM    = 140;   // CHECK: measure your wheels
    public static final double DRIVE_TICKS_PER_INCH =
            DRIVE_TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_MM / 25.4);

    // IMU (used by autonomous turns). TODO: set these two to match how the Control Hub is mounted:
    // which way the REV logo faces and which way the USB-C port points
    public static final String IMU_NAME = "imu";
    public static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO_DIRECTION =
            RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;   // hub on the robot's right side, logo facing outward
    public static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB_DIRECTION =
            RevHubOrientationOnRobot.UsbFacingDirection.UP;       // USB-C port pointing up

    // autonomous: drive forward with intake running, turn around, launch
    public static final double AUTO_DRIVE_INCHES      = 18;    // 1.5 feet
    public static final double AUTO_INIT_DRIVE        = 48;    // 4 feet
    public static final double AUTO_DRIVE_POWER       = 0.5;   // top speed
    public static final double AUTO_DRIVE_MIN_POWER   = 0.15;  // creep speed near the end
    public static final double AUTO_DRIVE_SLOW_KP     = 0.04;  // slows down as the target gets close
    public static final double AUTO_DRIVE_TIMEOUT_S   = 4.0;   // safety cutoff
    public static final boolean AUTO_INDEX_DURING_INTAKE = true; // index runs toward launcher while intaking

    public static final double AUTO_TURN_KP        = 1.6;   // power per radian of heading error
    public static final double AUTO_TURN_KD        = 0.15;  // damping on turn rate (rad/s)
    public static final double AUTO_TURN_MIN_POWER = 0.12;  // enough to overcome friction
    public static final double AUTO_TURN_MAX_POWER = 0.6;
    public static final double AUTO_TURN_TOL_RAD   = Math.toRadians(3);
    public static final double AUTO_TURN_RATE_TOL  = 0.3;   // rad/s counted as "stopped"
    public static final double AUTO_TURN_TIMEOUT_S = 2.5;   // safety cutoff

    // public static final double AUTO_SHOOT_SECONDS  = 6.0;
}
