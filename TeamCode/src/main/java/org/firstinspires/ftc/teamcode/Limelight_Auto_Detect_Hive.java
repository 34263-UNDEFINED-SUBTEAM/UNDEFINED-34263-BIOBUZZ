package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;


import java.util.List;


@Autonomous(name = "Shooting in Lower Hive")
public class Limelight_Auto_Detect_Hive extends LinearOpMode
{
// DECLARATIONS

    private Limelight3A limelight;

    // Shooter and transition settings

    private static final int PIPELINE = 0;

    private SimplifiedOdometryRobot_Pinpoint robot = new SimplifiedOdometryRobot_Pinpoint(this);


    public void runOpMode() {
        telemetry.addLine("The code is ready!");
        telemetry.addLine("1. Wait for April Tag to show");
        telemetry.addLine("2. Shoot for 10ish seconds");
        telemetry.addLine("3. Turn right 90 degrees");
        telemetry.addLine("4. Drive forward 24 inches");
        telemetry.addLine("5. Strafe left 5 inches");
        telemetry.addLine("Don't forget, the limelight does not control movement");
        telemetry.update();

        ElapsedTime timeout = new ElapsedTime();
        timeout.reset();
        boolean actionTaken = false;

        robot.initialize(true);

        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );

        telemetry.setMsTransmissionInterval(50);

        limelight.pipelineSwitch(PIPELINE);
        limelight.start();

        while (opModeIsActive()) {

            LLResult result = limelight.getLatestResult();

            telemetry.addLine("=== LIMELIGHT STATUS ===");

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

                List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
                for (LLResultTypes.FiducialResult fiducial : fiducials) {
                    int id = fiducial.getFiducialId(); // The ID number of the fiducial

                    int targetId = 42; //CHANGE NUMBER
                    if (id == targetId) {
                        robot.shootPollen(0.5);
                        robot.setPollenTransition(1.0);
                        telemetry.addData(">", "shoot");
                        telemetry.update();
                        sleep(15000);

                        telemetry.addData(">", "turn");
                        telemetry.update();
                        robot.turnTo(90, 0.5, 0.25);
                        sleep(100);

                        robot.drive(24, 0.5, 0.25);
                        telemetry.addData(">", "move forward");
                        telemetry.update();
                        sleep(400);

                        robot.strafe(6, 0.3, 0.25);
                        sleep(400);
                        telemetry.addData(">", "Finished");
                        telemetry.update();
                    }

                    int targetId2 = 43; //CHANGE NUMBER
                    if (id == targetId2) {
                        robot.shootPollen(0.5);
                        robot.setPollenTransition(1.0);
                        telemetry.addData(">", "shoot");
                        telemetry.update();
                        sleep(15000);

                        telemetry.addData(">", "turn");
                        telemetry.update();
                        robot.turnTo(90, 0.5, 0.25);
                        sleep(100);

                        robot.drive(24, 0.5, 0.25);
                        telemetry.addData(">", "move forward");
                        telemetry.update();
                        sleep(400);

                        robot.strafe(6, 0.3, 0.25);
                        sleep(400);
                        telemetry.addData(">", "Finished");
                        telemetry.update();
                    }
                }

            } else {

                telemetry.addLine(
                        "CONNECTED - NO TARGET DETECTED"

                );

            }

            if (timeout.seconds() > 25) {

                    telemetry.addData(">", "turn");
                    telemetry.update();
                    robot.turnTo(90, 0.5, 0.25);
                    sleep(100);

                    robot.drive(24, 0.5, 0.25);
                    telemetry.addData(">", "move forward");
                    telemetry.update();
                    sleep(400);

                    robot.strafe(6, 0.3, 0.25);
                    sleep(400);
                    telemetry.addData(">", "Hive never tipped - Finished");
                    telemetry.update();

            }

    }

}
}
