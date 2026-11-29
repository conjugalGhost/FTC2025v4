package org.firstinspires.ftc.teamcode.Logging;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.Auton.AutonConfig;
import org.firstinspires.ftc.teamcode.teleOp.TeleOpConfig;
import org.firstinspires.ftc.teamcode.SubSystem.Shooter;
import org.firstinspires.ftc.teamcode.SubSystem.Drive;
import org.firstinspires.ftc.teamcode.SubSystem.IMU;
import org.firstinspires.ftc.teamcode.SubSystem.Feeder;
import org.firstinspires.ftc.teamcode.SubSystem.Pickup;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.io.FileWriter;
import java.io.IOException;

/**
 * Unified Logger OpMode.
 * Logs subsystem data, IMU heading, battery voltage, and active Auton/TeleOp config values to CSV.
 */
@TeleOp(name="Unified Logger", group="Logging")
public class Logger extends LinearOpMode {
    private Shooter shooter;
    private Drive drive;
    private IMU imu;
    private Feeder feeder;
    private Pickup pickup;
    private FileWriter writer;
    private VoltageSensor battery;

    private boolean telemetryEnabled = true;
    private boolean detailMode = true;

    @Override
    public void runOpMode() throws InterruptedException {
        shooter = new Shooter(hardwareMap);
        drive   = new Drive(hardwareMap);
        feeder  = new Feeder(hardwareMap);
        pickup  = new Pickup(hardwareMap);

        try {
            imu = new IMU(hardwareMap);
        } catch (Exception e) {
            imu = null;
        }

        try {
            battery = hardwareMap.voltageSensor.iterator().next();
        } catch (Exception e) {
            battery = null;
        }

        try {
            // Create CSV file on Robot Controller
            writer = new FileWriter("/sdcard/FIRST/match_log.csv");

            // Expanded header row with Config Parameters
            writer.write("Time(ms),ShooterRPM,ExitVelocityFtPerSec,ShooterTargetPower,BatteryVoltage,"
                    + "AutonShooterPowerPct,TeleOpShooterPowerPct,TeleOpDriveScale,"
                    + "FL_ticks,FR_ticks,BL_ticks,BR_ticks,"
                    + "FL_power,FR_power,BL_power,BR_power,"
                    + "Heading,FeederState,FeederLeftTicks,FeederRightTicks,FeederAvgTicks,"
                    + "PickupState,PickupTicks,"
                    + "ShooterLeftVel,ShooterRightVel,ShooterAvgVel,"
                    + "TelemetryEnabled,DetailMode\n");
        } catch (IOException e) {
            telemetry.addLine("Failed to open log file");
            telemetry.update();
        }

        waitForStart();

        while (opModeIsActive()) {
            // Shooter values
            double rpm = shooter != null ? shooter.getRPM() : 0.0;
            double exitVel = shooter != null ? shooter.getExitVelocityFtPerSec() : 0.0;
            double targetPower = shooter != null ? shooter.getTargetPower() : 0.0;

            // Shooter velocities
            double leftVel = shooter != null ? shooter.getLeftVelocity() : 0.0;
            double rightVel = shooter != null ? shooter.getRightVelocity() : 0.0;
            double avgVel = (leftVel + rightVel) / 2.0;

            // Active Configuration Values
            double autonShooterPct = AutonConfig.shooterPowerPercentage;
            double teleOpShooterPct = TeleOpConfig.shooterPowerPercentage;
            double teleOpDriveScale = TeleOpConfig.driveSpeedScale;

            // Drive encoder positions & powers
            int fl = (drive != null && drive.getFrontLeft() != null) ? drive.getFrontLeft().getCurrentPosition() : 0;
            int fr = (drive != null && drive.getFrontRight() != null) ? drive.getFrontRight().getCurrentPosition() : 0;
            int bl = (drive != null && drive.getBackLeft() != null) ? drive.getBackLeft().getCurrentPosition() : 0;
            int br = (drive != null && drive.getBackRight() != null) ? drive.getBackRight().getCurrentPosition() : 0;

            double flPower = (drive != null && drive.getFrontLeft() != null) ? drive.getFrontLeft().getPower() : 0.0;
            double frPower = (drive != null && drive.getFrontRight() != null) ? drive.getFrontRight().getPower() : 0.0;
            double blPower = (drive != null && drive.getBackLeft() != null) ? drive.getBackLeft().getPower() : 0.0;
            double brPower = (drive != null && drive.getBackRight() != null) ? drive.getBackRight().getPower() : 0.0;

            // IMU heading
            double heading = imu != null ? imu.getHeading() : 0.0;

            // Feeder state and ticks
            int feederState = feeder != null ? feeder.getState() : 0;
            int feederLeftTicks = feeder != null ? feeder.getLeftPosition() : 0;
            int feederRightTicks = feeder != null ? feeder.getRightPosition() : 0;
            int feederAvgTicks = feeder != null ? feeder.getAveragePosition() : 0;

            // Pickup state and ticks
            int pickupState = pickup != null ? pickup.getState() : 0;
            int pickupTicks = pickup != null ? pickup.getAveragePosition() : 0;

            // Battery voltage
            double voltage = battery != null ? battery.getVoltage() : 0.0;

            // Log to CSV
            if (writer != null) {
                try {
                    writer.write(String.format("%d,%.0f,%.2f,%.2f,%.2f,"
                                    + "%.1f,%.1f,%.2f,"
                                    + "%d,%d,%d,%d,"
                                    + "%.2f,%.2f,%.2f,%.2f,"
                                    + "%.2f,%d,%d,%d,%d,"
                                    + "%d,%d,"
                                    + "%.2f,%.2f,%.2f,"
                                    + "%b,%b\n",
                            System.currentTimeMillis(), rpm, exitVel, targetPower, voltage,
                            autonShooterPct, teleOpShooterPct, teleOpDriveScale,
                            fl, fr, bl, br,
                            flPower, frPower, blPower, brPower,
                            heading, feederState, feederLeftTicks, feederRightTicks, feederAvgTicks,
                            pickupState, pickupTicks,
                            leftVel, rightVel, avgVel,
                            telemetryEnabled, detailMode));
                    writer.flush();
                } catch (IOException e) {
                    telemetry.addLine("Failed to write log");
                }
            }

            // Show live Driver Station telemetry output
            telemetry.addLine("=== UNIFIED LOGGER ===");
            telemetry.addData("Battery", "%.2f V", voltage);
            telemetry.addData("Heading", "%.1f°", heading);
            telemetry.addData("Auton Shooter Pct", "%.0f%%", autonShooterPct);
            telemetry.addData("TeleOp Shooter Pct", "%.0f%%", teleOpShooterPct);
            telemetry.addData("TeleOp Drive Scale", "%.0f%%", teleOpDriveScale * 100.0);

            if (shooter != null) shooter.updateTelemetry(telemetry);
            if (feeder != null) feeder.updateTelemetry(telemetry);
            if (pickup != null) pickup.updateTelemetry(telemetry);

            telemetry.update();
        }

        // Close file when done
        if (writer != null) {
            try {
                writer.close();
            } catch (IOException e) {
                telemetry.addLine("Failed to close log file");
                telemetry.update();
            }
        }
    }
}
