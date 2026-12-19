package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class PositionLockExperimental {

    double targetLf;
    double targetRf;
    double targetLb;
    double targetRb;
    double targetHeading;

    double kpHeading = 0.003;

    double kpDrive = 0.003;

    public double getHeading(IMU imu){
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    public void initLock(DcMotorEx lf, DcMotorEx rf, DcMotorEx rb, DcMotorEx lb, IMU imu){
        lf.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rf.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rb.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        lb.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        targetLf = lf.getCurrentPosition();
        targetRf = rf.getCurrentPosition();
        targetLb = lb.getCurrentPosition();
        targetRb = rb.getCurrentPosition();
        targetHeading = getHeading(imu);

    }

    public void lock(DcMotorEx lf, DcMotorEx rf, DcMotorEx rb, DcMotorEx lb, IMU imu){
        double headingError = AngleUnit.normalizeRadians(targetHeading - getHeading(imu));
        double rx = headingError * kpHeading;

        double lfPower = (targetLf - lf.getCurrentPosition()) * kpDrive - rx;
        double lbPower = (targetLb - lb.getCurrentPosition()) * kpDrive - rx;
        double rbPower = (targetRb - rb.getCurrentPosition()) * kpDrive + rx;
        double rfPower = (targetRf - rf.getCurrentPosition()) * kpDrive + rx;

        lf.setPower(Range.clip(lfPower, -1, 1));
        lb.setPower(Range.clip(lbPower, -1, 1));
        rb.setPower(Range.clip(rbPower, -1, 1));
        rf.setPower(Range.clip(rfPower, -1, 1));
    }

    public void exitLock(DcMotorEx lf, DcMotorEx rf, DcMotorEx rb, DcMotorEx lb, IMU imu){

    }
}
