package org.firstinspires.ftc.teamcode.teleOp;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.teamcode.SubSystem.Drive;
import org.firstinspires.ftc.teamcode.SubSystem.Feeder;
import org.firstinspires.ftc.teamcode.SubSystem.Pickup;
import org.firstinspires.ftc.teamcode.SubSystem.Shooter;

/**
 * Handles mapping of gamepad inputs to robot subsystem actions during TeleOp.
 */
public class RobotControls {

    private static boolean isFieldCentric = true;
    private static boolean previousToggleState = false;

    public static boolean isFieldCentric() {
        return isFieldCentric;
    }

    public static void handleControls(Gamepad gamepad1, Gamepad gamepad2, 
                                      Follower follower, Drive drive, Shooter shooter, 
                                      Feeder feeder, Pickup pickup) {
        // --- Drive control (Gamepad 1) ---
        double driveScale = GamepadMappings.isSlowModeActive(gamepad1) 
                ? TeleOpConfig.driveSlowModeScale 
                : TeleOpConfig.driveSpeedScale;

        double forward = GamepadMappings.getDriveForward(gamepad1) * driveScale;
        double strafe  = GamepadMappings.getDriveStrafe(gamepad1) * driveScale;  
        double turn    = GamepadMappings.getDriveRotate(gamepad1) * driveScale; 

        // Master toggle check: if usePedroPathing is TRUE, use Pedro Pathing
        if (TeleOpConfig.usePedroPathing && follower != null) {
            boolean currentToggleState = GamepadMappings.isFieldCentricTogglePressed(gamepad1);
            if (currentToggleState && !previousToggleState) {
                isFieldCentric = !isFieldCentric; // Toggle Field-Centric ON/OFF at runtime
            }
            previousToggleState = currentToggleState;

            follower.localizer.update();

            // Re-zero field-centric heading when reset button is pressed
            if (GamepadMappings.isResetIMUPressed(gamepad1)) {
                follower.setPose(Pose.zero());
            }

            double driveForward = forward;
            double driveStrafe  = strafe;

            if (isFieldCentric) {
                double heading = follower.localizer.pose().heading();
                driveForward = forward * Math.cos(-heading) - strafe * Math.sin(-heading);
                driveStrafe  = forward * Math.sin(-heading) + strafe * Math.cos(-heading);
            }

            follower.drivetrain.drive(new DrivePowers(driveForward, driveStrafe, turn), false);
        } else if (drive != null && drive.getFrontLeft() != null) {
            // === ORIGINAL DIRECT DRIVE CODE (Completely Bypasses Pedro Pathing) ===
            double frontLeftPower  = forward + strafe + turn;
            double backLeftPower   = forward - strafe + turn;
            double frontRightPower = forward - strafe - turn;
            double backRightPower  = forward + strafe - turn;

            double max = Math.max(1.0, Math.max(Math.abs(frontLeftPower),
                    Math.max(Math.abs(backLeftPower),
                            Math.max(Math.abs(frontRightPower), Math.abs(backRightPower)))));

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
