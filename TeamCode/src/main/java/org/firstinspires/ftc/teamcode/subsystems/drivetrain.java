package org.firstinspires.ftc.teamcode.subsystems;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robotConstants;
import com.arcrobotics.ftclib.controller.PIDFController;

public class drivetrain {
    private DcMotor leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive;
    private double leftFrontPower, rightFrontPower, leftBackPower, rightBackPower;

    private IMU imu;
    private PIDFController turnPID;
    private HardwareMap hw;


    public void init(HardwareMap hw, Telemetry telemetry) {
        leftFrontDrive  = hw.get(DcMotor.class, robotConstants.LEFT_FRONT);
        rightFrontDrive = hw.get(DcMotor.class, robotConstants.RIGHT_FRONT);
        leftBackDrive   = hw.get(DcMotor.class, robotConstants.LEFT_BACK);
        rightBackDrive  = hw.get(DcMotor.class, robotConstants.RIGHT_BACK);

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);

        leftFrontDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFrontDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftBackDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightBackDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        imu = hw.get(IMU.class, robotConstants.IMU_NAME);
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                robotConstants.HUB_LOGO_DIRECTION, robotConstants.HUB_USB_DIRECTION)));
        imu.resetYaw();

        turnPID=new PIDFController(0.01,0,0.005,0);

    }

    public void drive(double forward, double strafe, double rotate) {
        leftFrontPower = forward + strafe + rotate;
        rightFrontPower = forward - strafe - rotate;
        leftBackPower = forward - strafe + rotate;
        rightBackPower = forward + strafe - rotate;

        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }

    public double getYaw(){
        return imu.getRobotYawPitchRollAngles().getYaw();
    }


    public void turn(double angle){
        double newAngle=getYaw()+angle;
        double loss;
        double a;
        do{
            loss=((newAngle-getYaw()+540)%360+360)%360-180;
            if(loss==-180&&angle>0){
                loss=180;
            }
            a=turnPID.calculate(0,-loss);
            drive(0,0,a);
        }while(Math.abs(loss)>=1);
        drive(0,0,0);
    }

    public void stop() {
        drive(0, 0, 0);
    }
}