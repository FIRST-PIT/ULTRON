package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.List;

@TeleOp(name = "Limelight Test", group = "Test")
public class LimelightTest extends OpMode {

    private Limelight3A limelight;
    private int currentPipeline = 0;
    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;

    @Override
    public void init() {
        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(currentPipeline);
            limelight.start();
            telemetry.addData("Limelight", "Initialized on pipeline %d", currentPipeline);
        } catch (Exception e) {
            telemetry.addData("Limelight", "NOT FOUND — check USB and hub config");
        }

        telemetry.addData(">", "D-pad Up/Down = switch pipeline");
        telemetry.setMsTransmissionInterval(11);
    }

    @Override
    public void init_loop() {
        if (limelight == null) return;

        LLStatus status = limelight.getStatus();
        telemetry.addData("Status", "%s  %.0f°C  CPU %.0f%%  %d FPS",
                status.getName(), status.getTemp(), status.getCpu(), (int) status.getFps());
        telemetry.addData("Pipeline", "%d  (%s)", status.getPipelineIndex(), status.getPipelineType());
        telemetry.addData(">", "D-pad Up/Down = switch pipeline. Press Play to start.");
    }

    @Override
    public void loop() {
        if (limelight == null) {
            telemetry.addData("Limelight", "NOT CONNECTED");
            return;
        }

        boolean dpadUp = gamepad1.dpad_up;
        boolean dpadDown = gamepad1.dpad_down;
        if (dpadUp && !prevDpadUp && currentPipeline < 9) {
            currentPipeline++;
            limelight.pipelineSwitch(currentPipeline);
        }
        if (dpadDown && !prevDpadDown && currentPipeline > 0) {
            currentPipeline--;
            limelight.pipelineSwitch(currentPipeline);
        }
        prevDpadUp = dpadUp;
        prevDpadDown = dpadDown;

        LLStatus status = limelight.getStatus();
        telemetry.addData("Status", "%s  %.0f°C  CPU %.0f%%  %d FPS",
                status.getName(), status.getTemp(), status.getCpu(), (int) status.getFps());
        telemetry.addData("Pipeline", "%d  (%s)", status.getPipelineIndex(), status.getPipelineType());

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            telemetry.addData("Result", "No targets");
            return;
        }

        telemetry.addData("tx / ty", "%.1f° / %.1f°", result.getTx(), result.getTy());
        telemetry.addData("tx(nc) / ty(nc)", "%.1f° / %.1f°", result.getTxNC(), result.getTyNC());
        telemetry.addData("Latency", "%.0f ms (capture) + %.0f ms (targeting)",
                result.getCaptureLatency(), result.getTargetingLatency());

        Pose3D botpose = result.getBotpose();
        if (botpose != null) {
            telemetry.addData("BotPose", botpose.toString());
        }

        double[] pythonOutput = result.getPythonOutput();
        if (pythonOutput != null && pythonOutput.length > 0) {
            StringBuilder sb = new StringBuilder();
            for (int i = 0; i < pythonOutput.length; i++) {
                if (i > 0) sb.append(", ");
                sb.append(String.format("%.2f", pythonOutput[i]));
            }
            telemetry.addData("PythonOut", sb.toString());
        }

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        for (LLResultTypes.FiducialResult fr : fiducials) {
            telemetry.addData("AprilTag",
                    "ID %d  family %s  x %.1f°  y %.1f°",
                    fr.getFiducialId(), fr.getFamily(),
                    fr.getTargetXDegrees(), fr.getTargetYDegrees());
        }

        List<LLResultTypes.DetectorResult> detectors = result.getDetectorResults();
        for (LLResultTypes.DetectorResult dr : detectors) {
            telemetry.addData("Detector",
                    "%s  area %.1f%%",
                    dr.getClassName(), dr.getTargetArea());
        }

        List<LLResultTypes.ClassifierResult> classifiers = result.getClassifierResults();
        for (LLResultTypes.ClassifierResult cr : classifiers) {
            telemetry.addData("Classifier",
                    "%s  conf %.0f%%",
                    cr.getClassName(), cr.getConfidence() * 100);
        }

        List<LLResultTypes.ColorResult> colors = result.getColorResults();
        for (LLResultTypes.ColorResult cr : colors) {
            telemetry.addData("Color",
                    "x %.1f°  y %.1f°",
                    cr.getTargetXDegrees(), cr.getTargetYDegrees());
        }

        List<LLResultTypes.BarcodeResult> barcodes = result.getBarcodeResults();
        for (LLResultTypes.BarcodeResult br : barcodes) {
            telemetry.addData("Barcode", br.getData());
        }
    }

    @Override
    public void stop() {
        if (limelight != null) {
            limelight.stop();
        }
    }
}
