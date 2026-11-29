package org.firstinspires.ftc.teamcode.Auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name="**********  Park  **********", group="Auton")
public class AutonPark extends AutonBase {

    @Override
    protected void runAuton() {
        if (opModeIsActive()) {
            updateAutonTelemetry("1. Driving Forward (0.5s)");
            drive.setDrivePower(AutonConfig.Park.drivePower);
            sleep(AutonConfig.Park.driveTimeMs);
            drive.stop();

            updateAutonTelemetry("2. Sequence Complete");
        }
    }
}
