package org.firstinspires.ftc.teamcode.Auton;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.SubSystem.Drive;
import org.firstinspires.ftc.teamcode.SubSystem.Feeder;
import org.firstinspires.ftc.teamcode.SubSystem.IMU;
import org.firstinspires.ftc.teamcode.SubSystem.Pickup;
import org.firstinspires.ftc.teamcode.SubSystem.Shooter;

import org.firstinspires.ftc.teamcode.teleOp.TeleOpConfig;

import java.util.Map;

/**
 * Base class for Autonomous OpModes.
 */
public abstract class AutonBase extends LinearOpMode {
    protected Drive drive;
    protected IMU imu;
    protected Shooter shooter;
    protected Feeder feeder;
    protected Pickup pickup;

    protected boolean detailMode = false;
    protected boolean isRedAlliance = true; // override in child classes

    // Calibrated constant from field test (REV HD Hex 4:1 on 104mm wheels)
    protected static final double TICKS_PER_INCH = AutonConfig.ticksPerInch;

    protected ElapsedTime autonTimer;

    @Override
    public void runOpMode() throws InterruptedException {
        drive   = new Drive(hardwareMap);
        drive.setTrim(TeleOpConfig.driveTrimFL, TeleOpConfig.driveTrimFR, 
                      TeleOpConfig.driveTrimBL, TeleOpConfig.driveTrimBR);
        imu     = new IMU(hardwareMap);
        shooter = new Shooter(hardwareMap);
        feeder  = new Feeder(hardwareMap);
        pickup  = new Pickup(hardwareMap);

        imu.resetYaw();

        // Scan all configured motors in active Control Hub profile for telemetry
        StringBuilder motorList = new StringBuilder();
        try {
            for (Map.Entry<String, DcMotor> entry : hardwareMap.dcMotor.entrySet()) {
                motorList.append("'").append(entry.getKey()).append("' ");
            }
        } catch (Exception ignored) {}

        // Initialization Telemetry & Detailed Hardware Diagnostics
        telemetry.addLine("=== HARDWARE INITIALIZATION DIAGNOSTICS ===");
        telemetry.addData("Configured Motors", motorList.toString().isEmpty() ? "NONE DETECTED" : motorList.toString());
        telemetry.addData("FL Motor", (drive != null && drive.getFrontLeft() != null) ? "OK ('frontLeft')" : "NOT FOUND");
        telemetry.addData("FR Motor", (drive != null && drive.getFrontRight() != null) ? "OK ('frontRight')" : "NOT FOUND");
        telemetry.addData("BL Motor", (drive != null && drive.getBackLeft() != null) ? "OK ('backLeft')" : "NOT FOUND");
        telemetry.addData("BR Motor", (drive != null && drive.getBackRight() != null) ? "OK ('backRight')" : "NOT FOUND");
        telemetry.addData("Shooter Motor", (shooter != null && shooter.getMotor() != null) ? "OK" : "NOT FOUND");
        telemetry.addData("Feeder Motor", (feeder != null && feeder.getMotor() != null) ? "OK" : "NOT FOUND");
        telemetry.addData("Pickup Motor", (pickup != null && pickup.getMotor() != null) ? "OK" : "NOT FOUND");
        telemetry.addData("IMU Sensor", imu != null ? "OK (Yaw Reset)" : "NOT FOUND ('imu')");
        telemetry.addData("Shooter Power", "%.0f%%", AutonConfig.shooterPowerPercentage);
        telemetry.addData("Status", "Ready - Waiting for Start");
        telemetry.update();

        waitForStart();

        autonTimer = new ElapsedTime();

        if (opModeIsActive()) {
            runAuton();
        }
    }

    protected abstract void runAuton();

    // --- Drive forward/backward with heading hold (corrected) ---
    protected void driveStraightWithHeading(double inches, double power, double targetHeading) {
        int targetTicks = (int)(Math.abs(inches) * TICKS_PER_INCH);

        DcMotorEx fl = drive.getFrontLeft();
        DcMotorEx fr = drive.getFrontRight();
        DcMotorEx bl = drive.getBackLeft();
        DcMotorEx br = drive.getBackRight();

        // Reset encoders
        fl.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        fr.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        bl.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        br.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);

        // Run open-loop
        fl.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        fr.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        bl.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        br.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        // Tunable constants
        double base = power;          // positive = forward, negative = reverse
        final double kP = AutonConfig.DrivePID.kP;          // heading correction gain
        final double biasCap = AutonConfig.DrivePID.biasCap;  // max heading bias
        final double deadbandDeg = AutonConfig.DrivePID.deadbandDeg; // tolerance in degrees
        final double minMag = AutonConfig.DrivePID.minMag;   // minimum motor power
        final double timeoutSec = AutonConfig.DrivePID.timeoutSec; // safety timeout

        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive() && timer.seconds() < timeoutSec) {
            int avgTicks = (Math.abs(fl.getCurrentPosition()) + Math.abs(fr.getCurrentPosition())
                    + Math.abs(bl.getCurrentPosition()) + Math.abs(br.getCurrentPosition())) / 4;

            // Exit loop when target distance reached
            if (avgTicks >= targetTicks) {
                xBrake(0.18, 120);   // short clamp to kill momentum
                break;
            }

            // Normalize headings
            double currentHeading = imu.getHeading();
            currentHeading = ((currentHeading + 540) % 360) - 180;
            targetHeading  = ((targetHeading + 540) % 360) - 180;

            // Shortest-path error
            double err = targetHeading - currentHeading;
            err = ((err + 540) % 360) - 180;

            // Heading bias
            double bias = (Math.abs(err) < deadbandDeg) ? 0 : err * kP;
            bias = Math.max(-biasCap, Math.min(biasCap, bias));

            // Apply bias to sides
            double left  = base * (1.0 + bias);
            double right = base * (1.0 - bias);

            // Prevent unintended reversal
            if (Math.abs(left)  < minMag) left  = Math.copySign(minMag, left);
            if (Math.abs(right) < minMag) right = Math.copySign(minMag, right);

            drive.setMotorPowers(left, right, left, right);

            if (detailMode) {
                telemetry.addData("AvgTicks", avgTicks);
                telemetry.addData("TargetTicks", targetTicks);
                telemetry.addData("Heading", currentHeading);
                telemetry.addData("Error", err);
                telemetry.addData("Bias", bias);
                telemetry.addData("L/R", "%.2f / %.2f", left, right);
                telemetry.update();
            }
        }

        drive.stop();
    }

    // --- Turn to heading with IMU (corrected) ---
    protected void turnToHeading(double targetHeading) {
        turnToHeading(targetHeading, AutonConfig.turnMaxPower);
    }

    protected void turnToHeading(double targetHeading, double maxPower) {
        // Normalize target to -180..+180
        targetHeading = ((targetHeading + 540) % 360) - 180;

        drive.setRunModeAll(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        final double kP = AutonConfig.TurnPID.kP;
        final double minPower = AutonConfig.TurnPID.minPower;
        final double tolDeg = AutonConfig.TurnPID.tolDeg;
        final double timeoutSec = AutonConfig.TurnPID.timeoutSec;

        ElapsedTime t = new ElapsedTime();

        while (opModeIsActive() && t.seconds() < timeoutSec) {
            double current = imu.getHeading();
            current = ((current + 540) % 360) - 180;

            double err = targetHeading - current;
            err = ((err + 540) % 360) - 180;

            double cmd = err * kP;

            // Apply minimum power if outside tolerance
            if (Math.abs(cmd) < minPower && Math.abs(err) > tolDeg) {
                cmd = Math.copySign(minPower, err);
            }
            cmd = Math.max(-maxPower, Math.min(maxPower, cmd));

            drive.turn(-cmd);

            // Immediate exit loop once inside tolerance
            if (Math.abs(err) <= tolDeg) {
                xBrake(0.18, 120); // short clamp to kill momentum
                break;
            }

            if (detailMode) {
                telemetry.addData("Target", targetHeading);
                telemetry.addData("Current", current);
                telemetry.addData("Error", err);
                telemetry.addData("TurnCmd", cmd);
                telemetry.update();
            }
        }

        drive.stop();
        sleep(100);
    }

    // --- Strafe with heading hold (corrected) ---
    protected void driveStrafeWithHeading(double inches, double power, double targetHeading) {
        int targetTicks = (int)(Math.abs(inches) * TICKS_PER_INCH);

        DcMotorEx fl = drive.getFrontLeft();
        DcMotorEx fr = drive.getFrontRight();
        DcMotorEx bl = drive.getBackLeft();
        DcMotorEx br = drive.getBackRight();

        // Reset encoders
        fl.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        fr.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        bl.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        br.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);

        // Run open-loop
        fl.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        fr.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        bl.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        br.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        // Tunable constants
        double base = power;          // positive = strafe right, negative = strafe left
        final double kP = AutonConfig.StrafePID.kP;      // heading correction gain
        final double biasCap = AutonConfig.StrafePID.biasCap;  // max heading bias
        final double deadbandDeg = AutonConfig.StrafePID.deadbandDeg;
        final double minMag = AutonConfig.StrafePID.minMag;
        final double timeoutSec = AutonConfig.StrafePID.timeoutSec;

        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive() && timer.seconds() < timeoutSec) {
            int avgTicks = (Math.abs(fl.getCurrentPosition()) + Math.abs(fr.getCurrentPosition())
                    + Math.abs(bl.getCurrentPosition()) + Math.abs(br.getCurrentPosition())) / 4;

            // Exit loop when target distance reached
            if (avgTicks >= targetTicks) {
                xBrake(0.18, 120);   // clamp sideways drift
                break;
            }

            // Normalize headings
            double currentHeading = imu.getHeading();
            currentHeading = ((currentHeading + 540) % 360) - 180;
            targetHeading  = ((targetHeading + 540) % 360) - 180;

            // Shortest-path error
            double err = targetHeading - currentHeading;
            err = ((err + 540) % 360) - 180;

            // Heading bias
            double bias = (Math.abs(err) < deadbandDeg) ? 0 : err * kP;
            bias = Math.max(-biasCap, Math.min(biasCap, bias));

            // Apply bias to strafe powers
            double flPower = base * (1.0 + bias);
            double frPower = -base * (1.0 - bias);
            double blPower = -base * (1.0 + bias);
            double brPower = base * (1.0 - bias);

            // Prevent unintended reversal
            if (Math.abs(flPower) < minMag) flPower = Math.copySign(minMag, flPower);
            if (Math.abs(frPower) < minMag) frPower = Math.copySign(minMag, frPower);
            if (Math.abs(blPower) < minMag) blPower = Math.copySign(minMag, blPower);
            if (Math.abs(brPower) < minMag) brPower = Math.copySign(minMag, brPower);

            drive.setMotorPowers(flPower, frPower, blPower, brPower);

            if (detailMode) {
                telemetry.addData("AvgTicks", avgTicks);
                telemetry.addData("TargetTicks", targetTicks);
                telemetry.addData("Heading", currentHeading);
                telemetry.addData("Error", err);
                telemetry.addData("Bias", bias);
                telemetry.update();
            }
        }

        drive.stop();
    }

    // --- Subsystem helpers ---
    protected void resetHeading() { imu.resetYaw(); }

    protected void spinShooterForward() { shooter.shootForward(AutonConfig.shooterPowerPercentage); }
    protected void spinShooterForward(double percentage) { shooter.shootForward(percentage); }
    protected void spinShooterReverse() { shooter.shootReverse(); }
    protected void stopShooter() { shooter.stop(); }

    protected void feedForwardStep() { feeder.advanceOneStep(); }
    protected void feedReverseStep() { feeder.reverseOneStep(); }
    protected void stopFeeder() { feeder.stop(); }
    protected void startFeeder() { feeder.feedForward(); }
    protected void startFeederReverse() { feeder.feedReverse(AutonConfig.feederReversePower); }
    protected void startFeederReverse(double power) { feeder.feedReverse(power); }
    protected void openAFlap() { feeder.openAFlap(); }
    protected void closeAFlap() { feeder.closeAFlap(); }

    protected void startPickup() { pickup.intake(AutonConfig.pickupPower); }
    protected void startPickup(double power) { pickup.intake(power); }
    protected void stopPickup() { pickup.stop(); }

    protected void runFlappersForward() { shooter.runFlappersForward(AutonConfig.flapperPower); }
    protected void runFlappersForward(double power) { shooter.runFlappersForward(power); }
    protected void runFlappersReverse() { shooter.runFlappersReverse(AutonConfig.flapperPower); }
    protected void runFlappersReverse(double power) { shooter.runFlappersReverse(power); }
    protected void stopFlappers() { shooter.stopFlappers(); }

    protected void xBrake() {
        xBrake(AutonConfig.xBrakePower, AutonConfig.defaultxBrakeTimeMs);
    }

    protected void xBrake(double mag, long ms) {
        drive.setMotorPowers(+mag, -mag, -mag, +mag);
        sleep(ms);
        drive.stop();
    }

    protected void logShooterVelocity() {
        telemetry.addData("Shooter Left Vel", shooter.getLeftVelocity());
        telemetry.addData("Shooter Right Vel", shooter.getRightVelocity());
        telemetry.update();
    }

    /**
     * Updates Driver Station telemetry with real-time autonomous status & sensor data.
     * @param stepName Description of the current step executing.
     */
    protected void updateAutonTelemetry(String stepName) {
        telemetry.addLine("=== AUTONOMOUS TELEMETRY ===");
        telemetry.addData("STEP", stepName);
        telemetry.addData("Time", "%.2f s", autonTimer != null ? autonTimer.seconds() : 0.0);
        telemetry.addLine("--------------------------------------");

        if (imu != null) {
            telemetry.addData("Heading", "%.1f°", imu.getHeading());
        }

        if (shooter != null) {
            telemetry.addData("Shooter", "%.0f RPM (%.0f%% power)", 
                    shooter.getRPM(), AutonConfig.shooterPowerPercentage);
            telemetry.addData("Exit Speed", "%.1f ft/s", shooter.getExitVelocityFtPerSec());
        }

        if (feeder != null) {
            telemetry.addData("Feeder", feeder.getState() == 1 ? "Feeding" : feeder.getState() == -1 ? "Reverse" : "Stopped");
        }
        if (pickup != null) {
            telemetry.addData("Pickup", pickup.getState() == 1 ? "Intake" : pickup.getState() == -1 ? "Outtake" : "Stopped");
        }

        telemetry.addLine("======================================");
        telemetry.update();
    }
}
