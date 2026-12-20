package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

public final class robotConstants {
    private robotConstants() {}

    public static final String LEFT_FRONT  = "leftFrontDrive";
    public static final String RIGHT_FRONT = "rightFrontDrive";
    public static final String LEFT_BACK   = "leftBackDrive";
    public static final String RIGHT_BACK  = "rightBackDrive";

    // drive encoders: goBILDA 19.2:1 motors (537.7 ticks per wheel turn), 140mm Mecanum wheels
    public static final double DRIVE_TICKS_PER_REV  = 537.7;
    public static final double WHEEL_DIAMETER_MM    = 140;   // CHECK: measure your wheels
    public static final double DRIVE_TICKS_PER_INCH =
            DRIVE_TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_MM / 25.4);


    public static final String IMU_NAME = "imu";
    public static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO_DIRECTION =
            RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;   // hub on the robot's right side, logo facing outward
    public static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB_DIRECTION =
            RevHubOrientationOnRobot.UsbFacingDirection.UP;       // USB-C port pointing up
}
