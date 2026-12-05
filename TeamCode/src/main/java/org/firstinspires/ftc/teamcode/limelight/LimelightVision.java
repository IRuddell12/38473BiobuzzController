
package org.firstinspires.ftc.teamcode.limelight;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class LimelightVision {

    // ---------------------------------------------------------
    // CONFIGURATION
    // ---------------------------------------------------------

    public enum Alliance {
        BLUE,
        RED,
        ANY
    }

    public enum HivePosition {
        UP,
        DOWN,
        UNKNOWN
    }

    private static final double DEFAULT_CAMERA_PITCH = 60.0;

    private static final int DEFAULT_POLL_RATE = 50;

    private static final int OUTPUT_LENGTH = 8;

    private static final long MAX_RESULT_AGE_MS = 500;

    // ---------------------------------------------------------
    // HARDWARE
    // ---------------------------------------------------------

    private final Limelight3A limelight;

    private final int pipelineIndex;

    private Alliance alliance = Alliance.RED;

    // ---------------------------------------------------------
    // SNAPScript OUTPUTS
    // ---------------------------------------------------------

    private int clusterId = -1;

    private int tagCount = 0;

    private double range = Double.NaN;

    private double bearing = Double.NaN;

    private double height = Double.NaN;

    private double elevation = Double.NaN;

    private double stickerPitch = Double.NaN;

    private double roll = Double.NaN;

    private boolean valid = false;

    private long resultAgeMs = -1;

    private String errorMessage = "Waiting for Limelight";

    // ---------------------------------------------------------
    // CONSTRUCTOR
    // ---------------------------------------------------------

    public LimelightVision(
            HardwareMap hardwareMap,
            String hardwareName,
            int pipelineIndex
    ) {

        this.pipelineIndex = pipelineIndex;

        limelight = hardwareMap.get(
                Limelight3A.class,
                hardwareName
        );

        limelight.setPollRateHz(DEFAULT_POLL_RATE);

        limelight.pipelineSwitch(pipelineIndex);

        sendPythonInputs();

        limelight.start();
    }

    // ---------------------------------------------------------
    // ALLIANCE CONFIGURATION
    // ---------------------------------------------------------

    public void setAlliance(Alliance alliance) {

        this.alliance = alliance;

        sendPythonInputs();
    }

    private void sendPythonInputs() {

        int allianceCode;

        switch (alliance) {

            case BLUE:
                allianceCode = 1;
                break;

            case RED:
                allianceCode = 2;
                break;

            case ANY:
            default:
                allianceCode = 0;
                break;
        }

        limelight.updatePythonInputs(
                1.0,                    // llrobot[0]: use Java inputs
                allianceCode,           // llrobot[1]: alliance
                DEFAULT_CAMERA_PITCH,   // llrobot[2]: camera pitch
                0.0,
                0.0,
                0.0,
                0.0,
                0.0
        );
    }

    // ---------------------------------------------------------
    // MAIN UPDATE
    // Call continuously from your OpMode.
    // ---------------------------------------------------------

    public void update() {

        LLResult result = limelight.getLatestResult();

        if (result == null) {

            clearResults("No Limelight result");

            return;
        }

        resultAgeMs = limelight.getTimeSinceLastUpdate();

        if (resultAgeMs > MAX_RESULT_AGE_MS) {

            clearResults("Limelight result is stale");

            return;
        }

        if (!result.isValid()) {

            clearResults("Invalid Limelight result");

            return;
        }

        double[] output = result.getPythonOutput();

        if (output == null || output.length < OUTPUT_LENGTH) {

            clearResults("SnapScript output missing");

            return;
        }

        clusterId = (int) Math.round(output[0]);

        tagCount = (int) Math.round(output[1]);

        range = output[2];

        bearing = output[3];

        height = output[4];

        elevation = output[5];

        stickerPitch = output[6];

        roll = output[7];

        valid = clusterId >= 0 && tagCount > 0;

        if (valid) {
            errorMessage = "Target detected";
        } else {
            errorMessage = "No hive cluster detected";
        }
    }

    // ---------------------------------------------------------
    // RESET RESULTS
    // ---------------------------------------------------------

    private void clearResults(String reason) {

        clusterId = -1;

        tagCount = 0;

        range = Double.NaN;

        bearing = Double.NaN;

        height = Double.NaN;

        elevation = Double.NaN;

        stickerPitch = Double.NaN;

        roll = Double.NaN;

        valid = false;

        errorMessage = reason;
    }

    // ---------------------------------------------------------
    // CLUSTER IDENTIFICATION
    // ---------------------------------------------------------

    public String getClusterName() {

        switch (clusterId) {

            case 30:
                return "Red Scoring";

            case 34:
                return "Red Audience";

            case 38:
                return "Blue Audience";

            case 42:
                return "Blue Scoring";

            default:
                return "None";
        }
    }

    // ---------------------------------------------------------
    // BASIC STATUS
    // ---------------------------------------------------------

    public boolean hasTarget() {
        return valid;
    }

    public boolean isConnected() {
        return limelight.isConnected();
    }

    public boolean isRunning() {
        return limelight.isRunning();
    }

    public String getErrorMessage() {
        return errorMessage;
    }

    public long getResultAgeMs() {
        return resultAgeMs;
    }

    public int getPipelineIndex() {
        return pipelineIndex;
    }

    // ---------------------------------------------------------
    // ALLIANCE
    // ---------------------------------------------------------

    public Alliance getAlliance() {
        return alliance;
    }

    // ---------------------------------------------------------
    // DETECTION DATA
    // ---------------------------------------------------------

    public int getClusterId() {
        return clusterId;
    }

    public String getClusterNameValue() {
        return getClusterName();
    }

    public int getTagCount() {
        return tagCount;
    }

    public double getRange() {
        return range;
    }

    public double getBearing() {
        return bearing;
    }

    public double getHeight() {
        return height;
    }

    public double getElevation() {
        return elevation;
    }

    public double getStickerPitch() {
        return stickerPitch;
    }

    public double getRoll() {
        return roll;
    }

    // ---------------------------------------------------------
    // HIVE POSITION
    //
    // Not classified until physical measurements are calibrated.
    // ---------------------------------------------------------

    public HivePosition getHivePosition() {
        return HivePosition.UNKNOWN;
    }

    // ---------------------------------------------------------
    // SHUTDOWN
    // ---------------------------------------------------------

    public void stop() {
        limelight.stop();
    }
}
