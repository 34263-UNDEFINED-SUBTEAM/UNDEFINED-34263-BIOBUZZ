package org.firstinspires.ftc.teamcode;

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

               @Override
               public void init() {
                   limelight = hardwareMap.get(Limelight3A.class, "limelight");
                   limelight.setPollRateHz(100); //This sets how often we ask LimeLight3A for data (100 times per second)
                   limelight.start(); // Tells the Limelight to start looking!
                   limelight.pipelineSwitch(0); //Switch to pipeline number to 0
               }

               @Override
               public void start() {
                   super.start();
               }

               @Override
               public void loop() {
                   LLResult llResult = limelight.getLatestResult();
                   if (llResult != null && llResult.isValid()) {
                       telemetry.addData("Target X offset", llResult.getTx());
                       telemetry.addData("Target Y offset", llResult.getTy());
                       telemetry.addData("Target Area offset", llResult.getTa());
                       telemetry.addData("BotPose", llResult.getBotpose());
                       telemetry.addData(">", "forward", 45);
                       telemetry.addData("shoot", "forward", 0.6);
                       telemetry.update();}}}











