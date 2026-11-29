package org.firstinspires.ftc.teamcode.teleOp;

import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.teamcode.SubSystem.Drive;
import org.firstinspires.ftc.teamcode.SubSystem.Feeder;
import org.firstinspires.ftc.teamcode.SubSystem.Pickup;
import org.firstinspires.ftc.teamcode.SubSystem.Shooter;

/**
 * Handles mapping of gamepad inputs to robot subsystem actions during TeleOp.
 */
public class RobotControls {

    public static void handleControls(Gamepad gamepad1, Gamepad gamepad2, 
                                      Drive drive, Shooter shooter, 
                                      Feeder feeder, Pickup pickup) {
        // --- Drive control (Gamepad 1) ---
        double driveScale = GamepadMappings.isSlowModeActive(gamepad1) 
                ? TeleOpConfig.driveSlowModeScale 
                : TeleOpConfig.driveSpeedScale;

        double y  = GamepadMappings.getDriveForward(gamepad1) * driveScale;
        double x  = GamepadMappings.getDriveStrafe(gamepad1) * driveScale;  
        double rx = GamepadMappings.getDriveRotate(gamepad1) * driveScale; 

        double frontLeftPower  = y + x + rx;
        double backLeftPower   = y - x + rx;
        double frontRightPower = y - x - rx;
        double backRightPower  = y + x - rx;

        double max = Math.max(1.0, Math.max(Math.abs(frontLeftPower),
                Math.max(Math.abs(backLeftPower),
                        Math.max(Math.abs(frontRightPower), Math.abs(backRightPower)))));

        if (drive != null && drive.getFrontLeft() != null) {
            drive.setMotorPowers(frontLeftPower / max, frontRightPower / max, 
                                 backLeftPower / max, backRightPower / max);
        }

        // --- Pickup control ---
        if (pickup != null) {
            if (GamepadMappings.isIntakeActive(gamepad2)) {
                pickup.intake(TeleOpConfig.pickupIntakePower);
            } else if (GamepadMappings.isOuttakeActive(gamepad2)) {
                pickup.outtake(TeleOpConfig.pickupOuttakePower);
            } else {
                pickup.stop();
            }
        }

        // --- Shooter & Flapper control ---
        if (shooter != null) {
            if (GamepadMappings.isShootForwardActive(gamepad2)) {
                shooter.shootForward(TeleOpConfig.shooterPowerPercentage);
            } else if (GamepadMappings.isShootReverseActive(gamepad2)) {
                shooter.setPower(TeleOpConfig.shooterReversePower);
            } else {
                shooter.stop();
            }

            if (GamepadMappings.isFlappersForwardActive(gamepad2)) {
                shooter.runFlappersForward(TeleOpConfig.flapperForwardPower);
            } else if (GamepadMappings.isFlappersReverseActive(gamepad2)) {
                shooter.runFlappersReverse(TeleOpConfig.flapperReversePower);
            } else {
                shooter.stopFlappers();
            }
        }

        // --- Feeder and aFlap Servo control ---
        if (feeder != null) {
            if (GamepadMappings.isFeederForwardActive(gamepad2)) {
                feeder.feedForward(TeleOpConfig.feederForwardPower);
            } else if (GamepadMappings.isFeederReverseActive(gamepad2)) {
                feeder.feedReverse(TeleOpConfig.feederReversePower);
            } else {
                feeder.stop();
            }

            if (GamepadMappings.isOpenFlapActive(gamepad2)) {
                feeder.openAFlap();
            } else if (GamepadMappings.isCloseFlapActive(gamepad2)) {
                feeder.closeAFlap();
            }
        }
    }
}
