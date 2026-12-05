
package org.firstinspires.ftc.teamcode.limelight;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Limelight SnapScript Test", group = "Vision")

public class AprilTagLimelightTest extends LinearOpMode {

    private LimelightVision vision;

    // Change this to the pipeline slot containing your SnapScript.
    private static final int PIPELINE_INDEX = 0;

    @Override
    public void runOpMode() {

        vision = new LimelightVision(
                hardwareMap,
                "limelight",
                PIPELINE_INDEX
        );

        // ANY = see all four hive clusters.
        // Later, change this to RED or BLUE.
        vision.setAlliance(
                LimelightVision.Alliance.ANY
        );

        telemetry.addLine("Limelight SnapScript Test");
        telemetry.addLine("Initializing...");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            vision.update();

            telemetry.addLine("===== LIMELIGHT STATUS =====");

            telemetry.addData(
                    "Connected",
                    vision.isConnected()
            );

            telemetry.addData(
                    "Running",
                    vision.isRunning()
            );

            telemetry.addData(
                    "Pipeline",
                    vision.getPipelineIndex()
            );

            telemetry.addData(
                    "Alliance Filter",
                    vision.getAlliance()
            );

            telemetry.addData(
                    "Result Age (ms)",
                    vision.getResultAgeMs()
            );

            telemetry.addLine("");

            telemetry.addLine("===== DETECTION =====");

            telemetry.addData(
                    "Target Found",
                    vision.hasTarget()
            );

            telemetry.addData(
                    "Cluster ID",
                    vision.getClusterId()
            );

            telemetry.addData(
                    "Cluster Name",
                    vision.getClusterName()
            );

            telemetry.addData(
                    "Tags Visible",
                    vision.getTagCount()
            );

            telemetry.addLine("");

            telemetry.addLine("===== POSITION =====");

            telemetry.addData(
                    "Range (in)",
                    "%.2f",
                    vision.getRange()
            );

            telemetry.addData(
                    "Bearing (deg)",
                    "%.2f",
                    vision.getBearing()
            );

            telemetry.addData(
                    "Height (in)",
                    "%.2f",
                    vision.getHeight()
            );

            telemetry.addData(
                    "Elevation (deg)",
                    "%.2f",
                    vision.getElevation()
            );

            telemetry.addLine("");

            telemetry.addLine("===== ORIENTATION =====");

            telemetry.addData(
                    "Sticker Pitch (deg)",
                    "%.2f",
                    vision.getStickerPitch()
            );

            telemetry.addData(
                    "Roll (deg)",
                    "%.2f",
                    vision.getRoll()
            );

            telemetry.addData(
                    "Hive Position",
                    vision.getHivePosition()
            );

            telemetry.addLine("");

            telemetry.addData(
                    "Status",
                    vision.getErrorMessage()
            );

            telemetry.update();

            sleep(20);
        }

        vision.stop();
    }
}
