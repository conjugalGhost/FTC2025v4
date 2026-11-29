package org.firstinspires.ftc.teamcode.SubSystem;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Wrapper class for the Limelight 3A sensor to match the usage in TeleOp.
 */
public class Limelight {
    private Limelight3A limelight;
    private Telemetry telemetry;

    public Limelight(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(0);
            limelight.start();
        } catch (Exception e) {
            limelight = null;
            telemetry.addData("Limelight", "Not found in hardware map");
        }
    }

    public boolean hasTarget() {
        if (limelight == null) return false;
        LLResult result = limelight.getLatestResult();
        return result != null && result.isValid();
    }

    public double getX() {
        if (limelight == null) return 0.0;
        LLResult result = limelight.getLatestResult();
        return (result != null && result.isValid()) ? result.getTx() : 0.0;
    }

    public void stop() {
        if (limelight != null) {
            limelight.stop();
        }
    }
}
