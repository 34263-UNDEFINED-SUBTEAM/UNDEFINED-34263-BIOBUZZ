
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

@Autonomous(name = "AVT", group = "Tests")
public class AVT extends LinearOpMode {

    private Limelight3A limelight;

    private static final int PIPELINE = 0;

    @Override
    public void runOpMode() {

        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );

        telemetry.setMsTransmissionInterval(50);

        limelight.pipelineSwitch(PIPELINE);

        telemetry.addLine("AVT - LIMELIGHT TEST");
        telemetry.addData("Device", "Limelight 3A");
        telemetry.addData("Pipeline", PIPELINE);
        telemetry.addLine("Limelight initialized.");
        telemetry.addLine("Press START to begin.");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        limelight.start();

        try {
            while (opModeIsActive()) {

                LLResult result = limelight.getLatestResult();

                telemetry.addLine("===== AVT STATUS =====");

                if (result == null) {

                    telemetry.addLine("WAITING FOR LIMELIGHT DATA");

                } else if (result.isValid()) {

                    telemetry.addLine("TARGET DETECTED");

                    telemetry.addData(
                            "Horizontal Offset (tx)",
                            "%.2f degrees",
                            result.getTx()
                    );

                    telemetry.addData(
                            "Vertical Offset (ty)",
                            "%.2f degrees",
                            result.getTy()
                    );

                    Pose3D botpose = result.getBotpose();

                    telemetry.addData(
                            "Robot Pose",
                            botpose != null
                                    ? botpose.toString()
                                    : "Unavailable"
                    );

                } else {

                    telemetry.addLine(
                            "CONNECTED - NO TARGET DETECTED"
                    );
                }

                telemetry.addData("Pipeline", PIPELINE);
                telemetry.update();

                sleep(20);
            }

        } finally {
            limelight.stop();
        }
    }
}
