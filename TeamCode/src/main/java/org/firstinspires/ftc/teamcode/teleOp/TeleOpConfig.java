package org.firstinspires.ftc.teamcode.teleOp;

/**
 * Centralized Configuration & Power Tuning for TeleOp.
 * Adjust all TeleOp motor trims, speeds, thresholds, and power levels here in one central area.
 */
public class TeleOpConfig {

    // =========================================================================
    //                    PEDRO PATHING MASTER CODE TOGGLE
    // =========================================================================
    // Set to true to enable Pedro Pathing. Set to false to completely bypass Pedro
    // Pathing and run your original drive code directly.
    public static boolean usePedroPathing        = true;

    // =========================================================================
    //                    DRIVE MOTOR TRIMS & SPEED TUNING
    // =========================================================================
    public static double driveTrimFL             = .821;  // Front-Left motor trim
    public static double driveTrimFR             = .427;  // Front-Right motor trim
    public static double driveTrimBL             = .446;  // Back-Left motor trim
    public static double driveTrimBR             = 1.000;   // Back-Right motor trim

    public static double driveSpeedScale         = 1.0;    // Normal drive speed multiplier (1.0 = 100%)
    public static double driveSlowModeScale     = 0.4;    // Slow-mode drive speed multiplier (0.4 = 40%)
    public static double triggerThreshold        = 0.1;    // Gamepad trigger deadband threshold


    // =========================================================================
    //                    SUBSYSTEM POWER TUNING
    // =========================================================================
    // --- Shooter Tuning ---
    public static double shooterPowerPercentage  = 100.0; // Shooter power (0 to 100%)
    public static double shooterReversePower      = -0.5;  // Unjam reverse power

    // --- Pickup / Intake Tuning ---
    public static double pickupIntakePower        = 1.0;   // Intake motor power
    public static double pickupOuttakePower       = -0.8;  // Outtake motor power

    // --- Feeder & Servo Tuning ---
    public static double feederForwardPower       = 0.8;   // Feeder forward power
    public static double feederReversePower       = -1.0;  // Feeder reverse power
    public static double aFlapClosePosition       = 0.0;   // aFlap closed position (0°)
    public static double aFlapOpenPosition        = (135.0 + 40.0) / 270.0; // aFlap open position (175°)

    // --- Flapper Tuning ---
    public static double flapperForwardPower      = 1.0;   // Flappers forward power
    public static double flapperReversePower      = -1.0;  // Flappers reverse power
}
