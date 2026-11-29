package org.firstinspires.ftc.teamcode.SubSystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Subsystem for the Robot Pickup (Intake).
 */
public class Pickup {
    private DcMotor pickupMotor;
    private int state = 0; // 1 = intake, -1 = outtake, 0 = stopped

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

    public Pickup(HardwareMap hardwareMap) {
        pickupMotor = getMotor(hardwareMap, "pickup", "intake", "pickupMotor", "pickup_motor", "intake_motor", "intakeMotor", "sweeper");
        if (pickupMotor != null) {
            pickupMotor.setDirection(DcMotor.Direction.FORWARD);
            pickupMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            pickupMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    public void intake() {
        intake(1.0);
    }

    public void intake(double power) {
        if (pickupMotor != null) {
            pickupMotor.setPower(power);
            state = 1;
        }
    }

    public void outtake() {
        outtake(-0.8);
    }

    public void outtake(double power) {
        if (pickupMotor != null) {
            pickupMotor.setPower(power);
            state = -1;
        }
    }

    public void stop() {
        if (pickupMotor != null) {
            pickupMotor.setPower(0.0);
            state = 0;
        }
    }

    public DcMotor getMotor() {
        return pickupMotor;
    }

    public void resetEncoders() {
        if (pickupMotor != null) {
            pickupMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
            pickupMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
            state = 0;
        }
    }

    /**
     * Returns the current state of the pickup.
     * @return 1 for intake, -1 for outtake, 0 for stopped.
     */
    public int getState() {
        return state;
    }

    /**
     * Returns the current encoder position.
     */
    public int getPosition() {
        return pickupMotor != null ? pickupMotor.getCurrentPosition() : 0;
    }

    // Compatibility methods for Logger/Auton
    public int getLeftPosition() { return getPosition(); }
    public int getRightPosition() { return getPosition(); }
    public int getAveragePosition() { return getPosition(); }

    public void updateTelemetry(Telemetry telemetry) {
        telemetry.addLine("=== PICKUP ===");
        telemetry.addData("Status", pickupMotor != null ? "Ready" : "Not Found");
        telemetry.addData("State", state == 1 ? "Intake" : state == -1 ? "Outtake" : "Stopped");
        if (pickupMotor != null) {
            telemetry.addData("Power", "%.2f", pickupMotor.getPower());
            telemetry.addData("Position", getPosition());
        }
    }
}
