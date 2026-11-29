package org.firstinspires.ftc.teamcode.Auton;

/**
 * Centralized Configuration for Autonomous (Speeds, Powers, Timings, and Directions).
 * Adjust all autonomous speeds, durations, and turn angles here in one central area.
 */
public class AutonConfig {

    // =========================================================================
    //                    GLOBAL SPEED & POWER TUNING
    // =========================================================================
    public static double ticksPerInch           = 8.707; // REV HD Hex 4:1 on 104mm wheels (8.707 ticks/in)
    public static double shooterPowerPercentage = 100.0;  // Shooter power (0 to 100%)
    public static double drivePower             = 0.5;   // Default reverse drive power
    public static double turnMaxPower           = 0.3;   // Max motor power for turning to heading
    public static double counterPulsePower      = 0.35;  // Counter-pulse braking power
    public static double xBrakePower            = 0.30;  // X-clamp holding brake power
    public static double pickupPower            = 1.0;   // Pickup/intake motor power
    public static double feederReversePower     = -1.0;  // Feeder motor power
    public static double flapperPower           = 1.0;   // Flapper continuous servo power
    public static long   defaultxBrakeTimeMs    = 250;   // Default X-clamp brake hold time (ms)

    // --- Drive PID & Heading Hold Constants ---
    public static class DrivePID {
        public static double kP           = 0.015; // Heading correction gain
        public static double biasCap      = 0.25;  // Max heading bias
        public static double deadbandDeg  = 2.0;   // Tolerance in degrees
        public static double minMag       = 0.10;  // Minimum motor power
        public static double timeoutSec   = 5.0;   // Safety timeout (sec)
    }

    // --- Strafe PID Constants ---
    public static class StrafePID {
        public static double kP           = 0.015;
        public static double biasCap      = 0.25;
        public static double deadbandDeg  = 2.0;
        public static double minMag       = 0.10;
        public static double timeoutSec   = 5.0;
    }

    // --- Turn PID Constants ---
    public static class TurnPID {
        public static double kP           = 0.018; // Heading correction gain
        public static double minPower     = 0.06;  // Minimum turn power
        public static double tolDeg       = 0.5;   // Target tolerance (deg)
        public static double timeoutSec   = 3.0;   // Safety timeout (sec)
    }


    // =========================================================================
    //                    AUTON NEAR CONFIGURATION
    // =========================================================================
    public static class Near {
        public static double shooterSpoolTimeSec  = 1.250;   // Wait time for shooter to spool up (sec)
        public static long   pickupDelayMs        = 250;   // Delay before starting intake (ms)
        public static double shootingDurationSec  = 10.0;  // Total shooting duration from start (sec)

        public static double initialReversePower  = -0.5;  // Power for step 6 initial reverse
        public static long   initialReverseTimeMs = 300;   // Duration for step 6 initial reverse (ms)

        public static double turnAngleDeg         = 75.0;  // Rotate angle in degrees (33° left)

        // Mode Toggle: set true to drive 36 inches, or false to use 1200ms timed mode
        public static boolean useDistanceForFinalReverse = false;
        public static double finalReverseDistanceInches  = 36.0; // Distance target in inches

        public static double finalReversePower    = -0.5;  // Power for step 8 final reverse
        public static long   finalReverseTimeMs   = 1800;  // Fallback duration for step 8 final reverse (ms)
        public static long   counterPulseTimeMs   = 220;   // Counter-pulse brake time (ms)
        public static long   xBrakeTimeMs         = 250;   // X-clamp brake hold time (ms)
    }


    // =========================================================================
    //                    AUTON FAR CONFIGURATION
    // =========================================================================
    public static class Far {
        public static double shooterSpoolTimeSec  = 1.0;   // Wait time for shooter to spool up (sec)
        public static long   pickupDelayMs        = 250;   // Delay before starting intake (ms)
        public static double shootingDurationSec  = 10.0;  // Total shooting duration from start (sec)

        public static double initialReversePower  = -0.5;  // Power for step 6 initial reverse
        public static long   initialReverseTimeMs = 300;   // Duration for step 6 initial reverse (ms)

        public static double turnAngleDeg         = 30.0;  // Rotate angle in degrees (30° left)

        public static boolean useDistanceForFinalReverse = false;
        public static double finalReverseDistanceInches  = 36.0;

        public static double finalReversePower    = -0.7;  // Power for step 8 final reverse
        public static long   finalReverseTimeMs   = 1400;  // Duration for step 8 final reverse (ms)
        public static long   counterPulseTimeMs   = 220;   // Counter-pulse brake time (ms)
        public static long   xBrakeTimeMs         = 250;   // X-clamp brake hold time (ms)
    }


    // =========================================================================
    //                    AUTON PARK CONFIGURATION
    // =========================================================================
    public static class Park {
        public static double drivePower   = 0.5;   // Forward drive power
        public static long   driveTimeMs  = 750;   // Duration for forward drive (500 ms = 0.5 sec)
    }
}
