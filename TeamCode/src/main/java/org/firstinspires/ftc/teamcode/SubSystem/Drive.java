package org.firstinspires.ftc.teamcode.SubSystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Drive {
    private DcMotorEx frontLeft;
    private DcMotorEx frontRight;
    private DcMotorEx backLeft;
    private DcMotorEx backRight;

    // --- Trim Factors to balance motor performance ---
    // Decrease these (e.g., 0.95) for motors that are "too fast"
    private double trimFL = 0.990;
    private double trimFR = 0.975;
    private double trimBL = 0.975;
    private double trimBR = 1.000; // backRight is reported slow, others might need reduction

    // --- Speed Percentage / Limit ---
    // Enter a percentage value from 0 to 100 (e.g., 100 = full speed, 50 = half speed, 0 = stopped)
    private double driveSpeedPercentage = 100.0;

    private DcMotorEx getMotor(HardwareMap hardwareMap, String... names) {
        for (String name : names) {
            try {
                DcMotor m = hardwareMap.get(DcMotor.class, name);
                if (m instanceof DcMotorEx) return (DcMotorEx) m;
            } catch (Exception ignored) {}
            try {
                DcMotorEx motor = hardwareMap.get(DcMotorEx.class, name);
                if (motor != null) return motor;
            } catch (Exception ignored) {}
        }
        return null;
    }

    public Drive(HardwareMap hardwareMap) {
        frontLeft = getMotor(hardwareMap, "frontLeft", "front_left", "fl", "FL", "leftFront");
        if (frontLeft != null) {
            frontLeft.setDirection(DcMotorEx.Direction.FORWARD);
            frontLeft.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
            frontLeft.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        }

        frontRight = getMotor(hardwareMap, "frontRight", "front_right", "fr", "FR", "rightFront");
        if (frontRight != null) {
            frontRight.setDirection(DcMotorEx.Direction.FORWARD);
            frontRight.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
            frontRight.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        }

        backLeft = getMotor(hardwareMap, "backLeft", "back_left", "bl", "BL", "leftBack");
        if (backLeft != null) {
            backLeft.setDirection(DcMotorEx.Direction.FORWARD);
            backLeft.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
            backLeft.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        }

        backRight = getMotor(hardwareMap, "backRight", "back_right", "br", "BR", "rightBack");
        if (backRight != null) {
            backRight.setDirection(DcMotorEx.Direction.REVERSE);
            backRight.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
            backRight.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    public void setTrim(double fl, double fr, double bl, double br) {
        this.trimFL = fl;
        this.trimFR = fr;
        this.trimBL = bl;
        this.trimBR = br;
    }

    public void setDriveSpeedPercentage(double percentage) {
        this.driveSpeedPercentage = percentage;
    }

    public void setZeroPowerBehaviorAll(DcMotorEx.ZeroPowerBehavior behavior) {
        if (frontLeft != null) frontLeft.setZeroPowerBehavior(behavior);
        if (frontRight != null) frontRight.setZeroPowerBehavior(behavior);
        if (backLeft != null) backLeft.setZeroPowerBehavior(behavior);
        if (backRight != null) backRight.setZeroPowerBehavior(behavior);
    }

    // --- Core helpers with Trim applied ---

    public void setMotorPowers(double flP, double frP, double blP, double brP) {
        double speedScale = Math.max(0.0, Math.min(100.0, driveSpeedPercentage)) / 100.0;
        if (frontLeft != null)  frontLeft.setPower(flP * trimFL * speedScale);
        if (frontRight != null) frontRight.setPower(frP * trimFR * speedScale);
        if (backLeft != null)   backLeft.setPower(blP * trimBL * speedScale);
        if (backRight != null)  backRight.setPower(brP * trimBR * speedScale);
    }

    public void setDrivePower(double power) {
        setMotorPowers(power, power, power, power);
    }

    public void stop() {
        setMotorPowers(0, 0, 0, 0);
    }

    // --- Corrected turn method with trim ---
    public void turn(double power) {
        // Positive power = clockwise turn
        setMotorPowers(power, -power, power, -power);
    }

    // --- Accessors for AutonBase ---
    public DcMotorEx getFrontLeft() { return frontLeft; }
    public DcMotorEx getFrontRight() { return frontRight; }
    public DcMotorEx getBackLeft() { return backLeft; }
    public DcMotorEx getBackRight() { return backRight; }

    // Utility to set run mode for all motors
    public void setRunModeAll(DcMotorEx.RunMode mode) {
        if (frontLeft != null) frontLeft.setMode(mode);
        if (frontRight != null) frontRight.setMode(mode);
        if (backLeft != null) backLeft.setMode(mode);
        if (backRight != null) backRight.setMode(mode);
    }
}
