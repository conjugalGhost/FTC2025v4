package org.firstinspires.ftc.teamcode.SubSystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.teleOp.TeleOpConfig;

public class Feeder {
    private DcMotor feeder;
    private Servo aFlap;
    private int state = 0; // 1 = forward, -1 = reverse, 0 = stopped

    private DcMotor getMotor(HardwareMap hardwareMap, String... names) {
        for (String name : names) {
            try {
                DcMotor motor = hardwareMap.get(DcMotor.class, name);
                if (motor != null) return motor;
            } catch (Exception ignored) {}
            try {
                DcMotorEx motorEx = hardwareMap.get(DcMotorEx.class, name);
                if (motorEx != null) return motorEx;
            } catch (Exception ignored) {}
        }
        return null;
    }

    public Feeder(HardwareMap hardwareMap) {
        feeder = getMotor(hardwareMap, "feeder", "feederMotor", "feeder_motor", "conveyor", "feed", "index", "indexer", "transfer", "belt");
        if (feeder != null) {
            feeder.setDirection(DcMotor.Direction.FORWARD);
            feeder.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            feeder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        try {
            aFlap = hardwareMap.get(Servo.class, "aFlap");
            closeAFlap();
        } catch (Exception e) {
            aFlap = null;
        }
    }

    public void feedForward() {
        feedForward(0.8);
    }

    public void feedForward(double power) {
        if (feeder != null) {
            feeder.setPower(power);
            state = 1;
        }
    }

    public void feedReverse() {
        feedReverse(-1.0);
    }

    public void feedReverse(double power) {
        if (feeder != null) {
            feeder.setPower(power);
            state = -1;
        }
    }

    public void stop() {
        if (feeder != null) {
            feeder.setPower(0.0);
        }
        state = 0;
    }

    public void openAFlap() {
        openAFlap(TeleOpConfig.aFlapOpenPosition);
    }

    public void openAFlap(double pos) {
        if (aFlap != null) {
            aFlap.setPosition(pos);
        }
    }

    public void closeAFlap() {
        closeAFlap(TeleOpConfig.aFlapClosePosition);
    }

    public void closeAFlap(double pos) {
        if (aFlap != null) {
            aFlap.setPosition(pos);
        }
    }

    public void resetEncoders() {
        if (feeder != null) {
            feeder.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
            feeder.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        }
        state = 0;
    }

    public DcMotor getMotor() {
        return feeder;
    }

    public int getPosition() {
        return feeder != null ? feeder.getCurrentPosition() : 0;
    }
    
    // Compatibility methods for Auton and Logger
    public int getState() {
        return state;
    }

    public int getLeftPosition() {
        return getPosition();
    }

    public int getRightPosition() {
        return getPosition();
    }

    public int getAveragePosition() {
        return getPosition();
    }

    public void advanceOneStep() {
        feedForward();
    }

    public void reverseOneStep() {
        feedReverse();
    }

    public void updateTelemetry(Telemetry telemetry) {
        telemetry.addLine("=== FEEDER ===");
        telemetry.addData("State", state == 1 ? "Outtake" : state == -1 ? "Intake" : "Stopped");
        if (feeder != null) {
            telemetry.addData("Power", "%.2f", feeder.getPower());
            telemetry.addData("Position", getPosition());
        }
        if (aFlap != null) {
            telemetry.addData("aFlap Pos", "%.2f", aFlap.getPosition());
        }
    }
}
