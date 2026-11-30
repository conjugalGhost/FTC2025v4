package org.firstinspires.ftc.teamcode.teleOp;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * Centralized Button & Controller Assignment Configuration.
 * Easily rebind any gamepad button or joystick for Driver 1 (Gamepad 1) and Driver 2 (Gamepad 2).
 */
public class GamepadMappings {

    // =========================================================================
    //                    DRIVER 1 CONTROLS (GAMEPAD 1)
    // =========================================================================
    public static double getDriveForward(Gamepad gamepad1)   { return -gamepad1.left_stick_y; }
    public static double getDriveStrafe(Gamepad gamepad1)    { return gamepad1.left_stick_x; }
    public static double getDriveRotate(Gamepad gamepad1)    { return gamepad1.right_stick_x; }
    public static boolean isSlowModeActive(Gamepad gamepad1) { return gamepad1.left_bumper || gamepad1.right_bumper; }
    public static boolean isFieldCentricTogglePressed(Gamepad gamepad1) { return gamepad1.dpad_up || gamepad1.options || gamepad1.back; }
    public static boolean isResetIMUPressed(Gamepad gamepad1) { return gamepad1.dpad_down; }

    // =========================================================================
    //                    OPERATOR CONTROLS (GAMEPAD 2)
    // =========================================================================
    // --- Pickup / Intake ---
    public static boolean isIntakeActive(Gamepad gamepad2)   { return gamepad2.a; }
    public static boolean isOuttakeActive(Gamepad gamepad2)  { return gamepad2.b; }

    // --- Shooter ---
    public static boolean isShootForwardActive(Gamepad gamepad2) { return gamepad2.right_trigger > TeleOpConfig.triggerThreshold; }
    public static boolean isShootReverseActive(Gamepad gamepad2) { return gamepad2.left_trigger > TeleOpConfig.triggerThreshold; }

    // --- Flappers ---
    public static boolean isFlappersForwardActive(Gamepad gamepad2) { return gamepad2.right_bumper; }
    public static boolean isFlappersReverseActive(Gamepad gamepad2) { return gamepad2.left_bumper; }

    // --- Feeder ---
    public static boolean isFeederForwardActive(Gamepad gamepad2) { return gamepad2.y; }
    public static boolean isFeederReverseActive(Gamepad gamepad2) { return gamepad2.x; }

    // --- aFlap Servo ---
    public static boolean isOpenFlapActive(Gamepad gamepad2)  { return gamepad2.dpad_left; }
    public static boolean isCloseFlapActive(Gamepad gamepad2) { return gamepad2.dpad_right; }
}
