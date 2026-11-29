package org.firstinspires.ftc.teamcode.teleOp;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.SubSystem.Drive;
import org.firstinspires.ftc.teamcode.SubSystem.Feeder;
import org.firstinspires.ftc.teamcode.SubSystem.IMU;
import org.firstinspires.ftc.teamcode.SubSystem.Limelight;
import org.firstinspires.ftc.teamcode.SubSystem.Pickup;
import org.firstinspires.ftc.teamcode.SubSystem.Shooter;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "Scrap Cat", group = "TeleOp")
public class TeleOp extends OpMode {

    private Drive drive;
    private Shooter shooter;
    private Feeder feeder;
    private IMU imu;
    private Limelight limelight;
    private Pickup pickup;

    @Override
    public void init() {
        drive = new Drive(hardwareMap);
        drive.setTrim(TeleOpConfig.driveTrimFL, TeleOpConfig.driveTrimFR, 
                      TeleOpConfig.driveTrimBL, TeleOpConfig.driveTrimBR); 

        shooter = new Shooter(hardwareMap);
        feeder = new Feeder(hardwareMap);
        limelight = new Limelight(hardwareMap, telemetry);
        pickup = new Pickup(hardwareMap);
        
        try {
            imu = new IMU(hardwareMap);
        } catch (Exception e) {
            imu = null;
        }
        feeder.resetEncoders();
    }

    @Override
    public void loop() {
        // Delegate button/joystick assignments to RobotControls
        RobotControls.handleControls(gamepad1, gamepad2, drive, shooter, feeder, pickup);

        // --- Telemetry output ---
        if (imu != null) {
            try {
                telemetry.addData("Heading", "%.1f", imu.getHeading());
            } catch (Exception e) {
                telemetry.addData("IMU", "Not Responding");
            }
        }
        
        if (shooter != null) shooter.updateTelemetry(telemetry);
        if (pickup != null) pickup.updateTelemetry(telemetry);
        if (feeder != null) feeder.updateTelemetry(telemetry);

        if (limelight != null && limelight.hasTarget()) {
            telemetry.addData("Limelight", "Target Locked (TX: %.2f)", limelight.getX());
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.stop();
        if (drive != null) drive.stop();
        if (feeder != null) feeder.stop();
        if (limelight != null) limelight.stop();
        if (pickup != null) pickup.stop();
    }
}
