package org.firstinspires.ftc.teamcode.SubSystem;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Subsystem for the Robot Shooter (Flywheel Launcher).
 * Optimized for a single REV HD Hex motor setup with continuous rotation "flapper" servos.
 */
public class Shooter {
    private DcMotorEx shooter;
    private CRServo lFlap;
    private CRServo rFlap;
    
    private double targetVelocityTicksPerSec = 0;
    private double targetPower = 0;

    // Constants for REV HD Hex motors
    private static final double TICKS_PER_REV = 28.0; 
    private static final double WHEEL_DIAMETER_IN = 57.0 / 25.4; // 57mm converted to inches
    private static final double WHEEL_CIRCUMFERENCE_FT = Math.PI * WHEEL_DIAMETER_IN / 12.0;
    private static final double SLIP_FACTOR = 0.85;         // Compression/slip factor for exit velocity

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

    public Shooter(HardwareMap hardwareMap) {
        // Motor initialization
        shooter = getMotor(hardwareMap, "shooter", "flywheel", "shooterMotor", "shoot", 
                           "shooter_motor", "flywheel_motor", "launcher", "outtake", 
                           "shooter1", "shooter2", "motorShooter");
        if (shooter != null) {
            shooter.setDirection(DcMotorEx.Direction.FORWARD);
            shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        // CRServo initialization
        try {
            lFlap = hardwareMap.get(CRServo.class, "lFlap");

            if (lFlap != null) {
                lFlap.setDirection(CRServo.Direction.FORWARD);
            }
        } catch (Exception e) {
            lFlap = null;
        }

        try {
            rFlap = hardwareMap.get(CRServo.class, "rFlap");

            if (rFlap != null) {
                rFlap.setDirection(CRServo.Direction.REVERSE);
            }
        } catch (Exception e) {
            rFlap = null;
        }
    }

    public void runFlappersForward() {
        runFlappersForward(1.0);
    }

    public void runFlappersForward(double power) {
        if (lFlap != null) lFlap.setPower(power);
        if (rFlap != null) rFlap.setPower(power);
    }

    public void runFlappersReverse() {
        runFlappersReverse(-1.0);
    }

    public void runFlappersReverse(double power) {
        double p = power > 0 ? -power : power;
        if (lFlap != null) lFlap.setPower(p);
        if (rFlap != null) rFlap.setPower(p);
    }

    public void stopFlappers() {
        if (lFlap != null) lFlap.setPower(0.0);
        if (rFlap != null) rFlap.setPower(0.0);
    }

    // Compatibility methods for TeleOp
    public void openFlappers() { runFlappersForward(); }
    public void closeFlappers() { runFlappersReverse(); }

    /** Set shooter velocity in ticks per second (closed-loop) */
    public void setVelocity(double ticksPerSec) {
        targetVelocityTicksPerSec = ticksPerSec;
        targetPower = 0;
        if (shooter != null) {
            shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            shooter.setVelocity(targetVelocityTicksPerSec);
        }
    }

    /** Set shooter velocity in RPM */
    public void setTargetRPM(double rpm) {
        double ticksPerSec = (rpm / 60.0) * TICKS_PER_REV;
        setVelocity(ticksPerSec);
    }

    /** Set shooter power (open-loop, 0.0–1.0) */
    public void setPower(double power) {
        targetPower = power;
        targetVelocityTicksPerSec = 0; 
        if (shooter != null) {
            shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            shooter.setPower(targetPower);
        }
    }

    /** Presets for shooter speed */
    public void shootForward() {
        setPower(1.0); // Full power (100%) for normal driving / TeleOp
    }

    public void shootForward(double percentage) {
        setPower(percentage / 100.0); // Custom percentage (e.g., 90.0 for 90%)
    }

    public void shootReverse() {
        setPower(-0.5); // Reverse for clearing jams
    }

    public void stop() {
        targetVelocityTicksPerSec = 0;
        targetPower = 0;
        if (shooter != null) shooter.setPower(0);
    }

    public void stopAll() {
        stop();
        stopFlappers();
    }

    /** Accessors */
    public DcMotorEx getMotor() {
        return shooter;
    }

    public double getVelocity() { 
        return shooter != null ? shooter.getVelocity() : 0; 
    }
    
    // Compatibility methods for Auton and Logger
    public double getLeftVelocity() {
        return getVelocity();
    }

    public double getRightVelocity() {
        return getVelocity();
    }

    public double getRPM() {
        return (getVelocity() / TICKS_PER_REV) * 60.0;
    }

    public double getTargetRPM() {
        return (targetVelocityTicksPerSec / TICKS_PER_REV) * 60.0;
    }
    
    public double getTargetPower() {
        return targetPower;
    }

    public double getExitVelocityFtPerSec() {
        double rpm = getRPM();
        double surfaceSpeed = (rpm / 60.0) * WHEEL_CIRCUMFERENCE_FT;
        return surfaceSpeed * SLIP_FACTOR;
    }

    public boolean isAtTargetVelocity() {
        if (targetVelocityTicksPerSec == 0) return false;
        double error = Math.abs(targetVelocityTicksPerSec - getVelocity());
        return error < (TICKS_PER_REV * 2); // 2 revs/sec tolerance
    }

    /** Telemetry */
    public void updateTelemetry(Telemetry telemetry) {
        telemetry.addLine("=== SHOOTER ===");
        telemetry.addData("Motor", shooter != null ? "Ready" : "NOT FOUND");
        telemetry.addData("Flapper (lFlap)", lFlap != null ? "Ready (CR)" : "NOT FOUND");
        telemetry.addData("Flapper (rFlap)", rFlap != null ? "Ready (CR)" : "NOT FOUND");
        telemetry.addData("Current RPM", "%.0f", getRPM());
        telemetry.addData("Exit Velocity (ft/s)", "%.1f", getExitVelocityFtPerSec());
    }
}
