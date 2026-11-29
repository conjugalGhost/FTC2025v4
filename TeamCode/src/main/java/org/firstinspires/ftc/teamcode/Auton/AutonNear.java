package org.firstinspires.ftc.teamcode.Auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name="*********  Near  *********", group="Auton")
public class AutonNear extends AutonBase {

    @Override
    protected void runAuton() {
        ElapsedTime timer = new ElapsedTime();

        // Close aFlap at the beginning
        closeAFlap();

        // 1. Start shooter first
        updateAutonTelemetry("1. Spin Shooter (Spooling Up)");
        spinShooterForward();

        // 2. Wait set seconds for shooter spool
        while (opModeIsActive() && timer.seconds() < AutonConfig.Near.shooterSpoolTimeSec) {
            updateAutonTelemetry("1. Spooling Shooter...");
            idle();
        }

        // 3. Start feeder (reverse) and flaps (reverse)
        updateAutonTelemetry("2. Shooting & Feeding");
        startFeederReverse();
        runFlappersReverse();

        // Wait set milliseconds before starting pickup
        sleep(AutonConfig.Near.pickupDelayMs);
        startPickup();

        // 4. Run until set shooting duration seconds have elapsed from start
        while (opModeIsActive() && timer.seconds() < AutonConfig.Near.shootingDurationSec) {
            updateAutonTelemetry("2. Shooting Active");
            idle();
        }

        // 5. Stop shooter, feeder, pickup, and flaps
        updateAutonTelemetry("3. Shutdown Motors");
        stopShooter();
        stopFeeder();
        stopPickup();
        stopFlappers();

        // 6. Run initial reverse drive
        if (opModeIsActive()) {
            updateAutonTelemetry("4. Initial Reverse Drive");
            drive.setDrivePower(AutonConfig.Near.initialReversePower);
            sleep(AutonConfig.Near.initialReverseTimeMs);
            drive.stop();
        }

        // 7. Rotate left set degrees
        if (opModeIsActive()) {
            updateAutonTelemetry("5. Turn to Heading (" + AutonConfig.Near.turnAngleDeg + "°)");
            turnToHeading(AutonConfig.Near.turnAngleDeg);
        }

        // 8. Drive reverse (distance or timed) and apply strong straight brake
        if (opModeIsActive()) {
            if (AutonConfig.Near.useDistanceForFinalReverse) {
                // Distance Mode: drive reverse 36 inches while maintaining heading
                updateAutonTelemetry("6. Reverse 36 Inches (" + AutonConfig.Near.finalReverseDistanceInches + "\")");
                driveStraightWithHeading(-AutonConfig.Near.finalReverseDistanceInches, 
                                         AutonConfig.Near.finalReversePower, 
                                         AutonConfig.Near.turnAngleDeg);
            } else {
                // Timed Mode (fallback): drive reverse for 1200ms
                updateAutonTelemetry("6. Final Reverse Drive (Timed)");
                drive.setDrivePower(AutonConfig.Near.finalReversePower);
                sleep(AutonConfig.Near.finalReverseTimeMs);
            }

            // Counter-pulse and X-clamp brake
            drive.setDrivePower(AutonConfig.counterPulsePower); // Counter-pulse to kill reverse momentum
            sleep(AutonConfig.Near.counterPulseTimeMs);
            xBrake(AutonConfig.xBrakePower, AutonConfig.Near.xBrakeTimeMs); // Trimmed X-clamp brake
            drive.stop();
        }

        // 9. Open aFlap
        updateAutonTelemetry("7. Sequence Complete");
        openAFlap();
    }
}
