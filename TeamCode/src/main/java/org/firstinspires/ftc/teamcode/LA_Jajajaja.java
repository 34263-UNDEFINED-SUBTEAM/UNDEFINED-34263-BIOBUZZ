package org.firstinspires.ftc.teamcode;

import static java.lang.Thread.sleep;

import android.gesture.GestureOverlayView;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.openftc.apriltag.ApriltagDetectionJNI;

@Autonomous
public class LA_Jajajaja extends OpMode {

    private Limelight3A limelight;
    private Telemetry telemetry;

    @Override
    public void init() {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.start();

        limelight.pipelineSwitch(0); // AprilTag pipeline
    }

    @Override
    public void loop() {
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            double tx = result.getTx();
            double ty = result.getTy();
            telemetry.addData("TX", tx);
            telemetry.addData("TY", ty);

            // Aim: Strafe/turn until target is centered
            double targetTx = 0.0;
            double targetTy = 0.0;

            // Shoot when target is centered within 3 degrees
            if (Math.abs(tx) <= 3.0 && Math.abs(ty) <= 3.0) {
                // Trigger shoot mechanism here
                shoot();
            }

            // Once shotted, drive to target's field position
            // Use AprilTag pose from Limelight or your own AprilTag processor
            driveToTarget();
        } else {
            telemetry.addData("Limelight", "No target");
        }
        telemetry.update();
    }

    private void shoot() {
        // Example: fire shooter
        shoot();
        shoot();
    }

    private void driveToTarget() {
        // Example: use AutoDriveToAprilTag subsystem
        // autoDriveToAprilTag(targetPose, distanceUnit, tolerance);
    }

    @Override
    public void stop() {
        limelight.stop();
    }
}


