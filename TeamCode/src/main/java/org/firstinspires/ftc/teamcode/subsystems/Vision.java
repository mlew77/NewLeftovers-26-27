package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.utilities.Alliance;

import java.util.List;

public class Vision {
    private static final int RedHivePipeline = 0;
    private static final int BlueHivePipeline = 1;

    private final Limelight3A limelight;
    private int pipeline = RedHivePipeline;
    private LLResultTypes.FiducialResult hiveTag;   // the hive tag seen this loop, or null

    public Vision(HardwareMap hardwareMap) {
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight != null) {
            limelight.pipelineSwitch(pipeline);
            limelight.start();   // without start(), getLatestResult() returns null
        }
    }

    /** Picks the hive pipeline for your alliance. Call once during init. */
    public void setAlliance(Alliance alliance) {
        pipeline = (alliance == Alliance.RED) ? RedHivePipeline : BlueHivePipeline;
        if (limelight != null) limelight.pipelineSwitch(pipeline);
    }

    /** Call once every loop. */
    public void update() {
        hiveTag = null;
        if (limelight == null) return;

        LLResult result = limelight.getLatestResult();
        // Skip results left over from before a pipeline switch
        if (result == null || !result.isValid() || result.getPipelineIndex() != pipeline) return;

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags != null && !tags.isEmpty()) {
            hiveTag = tags.get(0);   // your pipelines only detect your own hive tag
        }
    }

    public boolean hasTarget() { return hiveTag != null; }


    public double getTx() { return hasTarget() ? hiveTag.getTargetXDegrees() : 0; }


    public double getDistanceToHive() {
        if (!hasTarget()) return 0;
        Position p = hiveTag.getTargetPoseCameraSpace().getPosition();   // the Limelight gives meters
        return p.unit.toInches(Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z));
    }

    public void addTelemetry(Telemetry t) {
        if (limelight == null) { t.addData("Vision", "NOT CONNECTED"); return; }
        t.addData("Hive tag", hasTarget() ? "ID " + hiveTag.getFiducialId() : "not seen");
        if (hasTarget()) {
            t.addData("tx (deg)", "%.1f", getTx());
            t.addData("Distance (in)", "%.1f", getDistanceToHive());
        }
    }
}
