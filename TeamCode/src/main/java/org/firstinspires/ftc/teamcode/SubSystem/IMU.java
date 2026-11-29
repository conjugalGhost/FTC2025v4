package org.firstinspires.ftc.teamcode.SubSystem;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class IMU {
    private GoBildaPinpointDriver pinpoint;
    private com.qualcomm.robotcore.hardware.IMU revImu;
    private boolean usingPinpoint = false;

    public IMU(HardwareMap hardwareMap) {
        // First safely try to look up the goBILDA Pinpoint computer using tryGet
        try {
            pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, "pinpoint");
            if (pinpoint != null) {
                usingPinpoint = true;
                pinpoint.resetPosAndIMU();
            }
        } catch (Throwable ignored) {
            pinpoint = null;
            usingPinpoint = false;
        }

        // Fallback to REV Internal IMU if Pinpoint is not connected or configured
        if (!usingPinpoint) {
            try {
                revImu = hardwareMap.tryGet(com.qualcomm.robotcore.hardware.IMU.class, "imu");
                if (revImu != null) {
                    RevHubOrientationOnRobot.LogoFacingDirection logoDirection = RevHubOrientationOnRobot.LogoFacingDirection.UP;
                    RevHubOrientationOnRobot.UsbFacingDirection usbDirection = RevHubOrientationOnRobot.UsbFacingDirection.LEFT;
                    RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(logoDirection, usbDirection);
                    revImu.initialize(new com.qualcomm.robotcore.hardware.IMU.Parameters(orientationOnRobot));
                    revImu.resetYaw();
                }
            } catch (Throwable ignored) {
                revImu = null;
            }
        }
    }

    /** Returns true if currently using the goBILDA Pinpoint IMU. */
    public boolean isUsingPinpoint() {
        return usingPinpoint;
    }

    /** Returns the robot's yaw (heading) in degrees. */
    public double getHeading() {
        if (usingPinpoint && pinpoint != null) {
            try {
                pinpoint.update();
                Pose2D pose = pinpoint.getPosition();
                return AngleUnit.DEGREES.normalize(pose.getHeading(AngleUnit.DEGREES));
            } catch (Throwable e) {
                return 0.0;
            }
        } else if (revImu != null) {
            try {
                return AngleUnit.DEGREES.normalize(
                        revImu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES)
                );
            } catch (Throwable e) {
                return 0.0;
            }
        }
        return 0.0;
    }

    /** Returns the robot's pitch in degrees. */
    public double getPitch() {
        if (usingPinpoint && pinpoint != null) {
            return 0.0;
        } else if (revImu != null) {
            try {
                return revImu.getRobotYawPitchRollAngles().getPitch(AngleUnit.DEGREES);
            } catch (Throwable e) {
                return 0.0;
            }
        }
        return 0.0;
    }

    /** Returns the robot's roll in degrees. */
    public double getRoll() {
        if (usingPinpoint && pinpoint != null) {
            return 0.0;
        } else if (revImu != null) {
            try {
                return revImu.getRobotYawPitchRollAngles().getRoll(AngleUnit.DEGREES);
            } catch (Throwable e) {
                return 0.0;
            }
        }
        return 0.0;
    }

    /** Resets the yaw so the current heading becomes 0°. */
    public void resetYaw() {
        if (usingPinpoint && pinpoint != null) {
            try {
                pinpoint.resetPosAndIMU();
            } catch (Throwable ignored) {}
        } else if (revImu != null) {
            try {
                revImu.resetYaw();
            } catch (Throwable ignored) {}
        }
    }

    /** Logs yaw/pitch/roll to telemetry. */
    public void logTelemetry(Telemetry telemetry) {
        telemetry.addData("IMU Source", usingPinpoint ? "goBILDA Pinpoint" : (revImu != null ? "REV Internal IMU" : "NONE"));
        telemetry.addData("Heading", "%.1f°", getHeading());
        if (!usingPinpoint && revImu != null) {
            telemetry.addData("Pitch", "%.1f°", getPitch());
            telemetry.addData("Roll", "%.1f°", getRoll());
        }
        telemetry.update();
    }
}
