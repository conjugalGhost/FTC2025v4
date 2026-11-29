package org.firstinspires.ftc.teamcode.Auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name="**********  Far  **********", group="Auton")
public class AutonFar extends AutonBase {

    @Override
    protected void runAuton() {
        ElapsedTime timer = new ElapsedTime();

        // Close aFlap at the beginning
        closeAFlap();

        // 1. Start shooter first
        updateAutonTelemetry("1. Spin Shooter (Spooling Up)");
        spinShooterForward();

        // 2. Wait set seconds for shooter spool
        while (opModeIsActive() && timer.seconds() < AutonConfig.Far.shooterSpoolTimeSec) {
            updateAutonTelemetry("1. Spooling Shooter...");
            idle();
        }

        // 3. Start feeder (reverse) and flaps (reverse)
        updateAutonTelemetry("2. Shooting & Feeding");
        startFeederReverse();
        runFlappersReverse();

        // Wait set milliseconds before starting pickup
        sleep(AutonConfig.Far.pickupDelayMs);
        startPickup();

        // 4. Run until set shooting duration seconds have elapsed from start
        while (opModeIsActive() && timer.seconds() < AutonConfig.Far.shootingDurationSec) {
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
            drive.setDrivePower(AutonConfig.Far.initialReversePower);
            sleep(AutonConfig.Far.initialReverseTimeMs);
            drive.stop();
        }

        // 7. Rotate left set degrees
        if (opModeIsActive()) {
            updateAutonTelemetry("5. Turn to Heading (" + AutonConfig.Far.turnAngleDeg + "°)");
            turnToHeading(AutonConfig.Far.turnAngleDeg);
        }

        // 8. Drive reverse for set ms and apply strong straight brake
        if (opModeIsActive()) {
            updateAutonTelemetry("6. Final Reverse Drive & Brake");
            drive.setDrivePower(AutonConfig.Far.finalReversePower);
            sleep(AutonConfig.Far.finalReverseTimeMs);
            drive.setDrivePower(AutonConfig.counterPulsePower); // Counter-pulse to kill reverse momentum
            sleep(AutonConfig.Far.counterPulseTimeMs);
            xBrake(AutonConfig.xBrakePower, AutonConfig.Far.xBrakeTimeMs); // Trimmed X-clamp brake
            drive.stop();
        }

        // 9. Open aFlap
        updateAutonTelemetry("7. Sequence Complete");
        openAFlap();
    }
}
