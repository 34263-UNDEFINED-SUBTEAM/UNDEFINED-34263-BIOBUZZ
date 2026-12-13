/* Created by Phil Malone. 2023.
    This class illustrates my simplified Odometry Strategy.
    It implements basic straight line motions but with heading and drift controls to limit drift.
    See the readme for a link to a video tutorial explaining the operation and limitations of the code.
 */

// problem

package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.List;



/*
 * This OpMode illustrates a teleop OpMode for an Omni robot.
 * An external "Robot" class is used to manage all motor/sensor interfaces, and to assist driving functions.
 * The IMU gyro is used to stabilize the heading when the operator is not requesting a turn.
 */

@TeleOp(name ="limelight attempt 2")
public class Limelight_Teleop_2 extends LinearOpMode
{
    final double SAFE_DRIVE_SPEED   = 1.0 ; // Adjust this to your robot and your driver.  Slower usually means more accuracy.  Max value = 1.0
    final double SAFE_STRAFE_SPEED  = 1.0 ; // Adjust this to your robot and your driver.  Slower usually means more accuracy.  Max value = 1.0
    final double SAFE_YAW_SPEED     = 0.5 ; // Adjust this to your robot and your driver.  Slower usually means more accuracy.  Max value = 1.0
    final double HEADING_HOLD_TIME  = 8.0 ; // How long to hold heading once all driver input stops. (This Avoids effects of Gyro Drift)

    // local parameters
    ElapsedTime stopTime   = new ElapsedTime();  // Use for timeouts.
    boolean autoHeading    = false; // used to indicate when heading should be locked.
    // Create an instance of the sensor

    // get an instance of the "Robot" class.


    private SimplifiedOdometryRobot_Pinpoint robot = new SimplifiedOdometryRobot_Pinpoint(this);
    private Limelight3A limelight;
    private IMU imu;


    @Override public void runOpMode()
    {
        // Initialize the drive hardware & Turn on telemetry
        robot.initialize(true);

        // Wait for driver to press start
        while(opModeInInit()) {
            telemetry.addData(">", "Touch Play to drive");
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(0); //0 is...
            limelight.setPollRateHz(100);
            // Read and display sensor data
            robot.readSensors();
            telemetry.update();
            limelight.start();
        }

        while (opModeIsActive())
        {
            robot.readSensors();

            // Allow the driver to reset the gyro by pressing both small gamepad buttons
            if(gamepad1.options && gamepad1.share){
                robot.resetHeading();
                robot.resetOdometry();
            }
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                double tx = result.getTx(); // How far left or right the target is (degrees)
                double ty = result.getTy(); // How far up or down the target is (degrees)
                double ta = result.getTa(); // How big the target looks (0%-100% of the image)

                telemetry.addData("Target X", tx);
                telemetry.addData("Target Y", ty);
                telemetry.addData("Target Area", ta);
            } else {
                telemetry.addData("Limelight", "No Targets");
            }


            // read joystick values and scale according to limits set at top of this file
            double drive  = gamepad1.left_stick_y * SAFE_DRIVE_SPEED;      //  Fwd/back on left stick
            double strafe = 0;
            double yaw    = (gamepad1.left_trigger - gamepad1.right_trigger) * SAFE_YAW_SPEED;       //  Rotate on right stick
            double intake = gamepad1.right_stick_x; // intake

            //  OR... For special conditions, Use the DPAD to make pure original motions
            if (gamepad1.left_bumper) {
                strafe = SAFE_STRAFE_SPEED;
            } else if (gamepad1.right_bumper) {
                strafe = -SAFE_STRAFE_SPEED;
            } else if (gamepad1.left_stick_y > 0.2) {
                drive = -SAFE_DRIVE_SPEED;
            } else if (gamepad1.left_stick_y < -0.2) {
                drive = SAFE_STRAFE_SPEED;
            }

            double robotYaw = imu.getAngularOrientation().firstAngle;
            limelight.updateRobotOrientation(robotYaw);
            if (result != null && result.isValid()) {
                Pose3D botpose_mt2 = result.getBotpose_MT2();
                if (botpose_mt2 != null) {
                    double x = botpose_mt2.getPosition().x;
                    double y = botpose_mt2.getPosition().y;
                    telemetry.addData("MT2 Location:", "(" + x + ", " + y + ")");
                }
            }

            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
            for (LLResultTypes.FiducialResult fiducial : fiducials) {
                int id = fiducial.getFiducialId(); // The ID number of the fiducial
                double x = detection.getTargetXDegrees(); // Where it is (left-right)
                double y = detection.getTargetYDegrees(); // Where it is (up-down)
                double StrafeDistance_3D = fiducial.getRobotPoseTargetSpace().getY();
                telemetry.addData("Fiducial " + id, "is " + distance + " meters away");
            }

            // This is where we heep the robot heading locked so it doesn't turn while driving or strafing in a straight line.
            // Is the driver turning the robot, or should it hold its heading?
            if (Math.abs(yaw) > 0.05) {
                // driver is commanding robot to turn, so turn off auto heading.
                autoHeading = false;
            } else {
                // If we are not already locked, wait for robot to stop rotating (<2 deg per second) and then lock-in the current heading.
                if (!autoHeading && Math.abs(robot.getTurnRate()) < 2.0) {
                    robot.yawController.reset(robot.getHeading());  // Lock in the current heading
                    autoHeading = true;
                }
            }

            // If auto heading is on, override manual yaw with the value generated by the heading controller.
            if (autoHeading) {
                yaw = robot.yawController.getOutput(robot.getHeading());
            }

            //  Drive the wheels based on the desired axis motions
            robot.moveRobot(drive, strafe, yaw);

            // Gamepad 1. Up moves forward down moves backward. None stops it.
            double intakePower = -gamepad1.right_stick_y;
            if (Math.abs(intakePower) < 0.05) {
                if (Math.abs(intakePower) < 0.01) {
                    intakePower = 0.0;
                } else if (Math.abs(intakePower) < 0.02) {
                    intakePower = 0.02;
                } else if (Math.abs(intakePower) < 0.03) {
                    intakePower = 0.035;
                } else if (Math.abs(intakePower) < 0.04) {
                    intakePower = 0.07;
                }
            }

            robot.setIntakePower(intakePower);
            telemetry.addData("Intake", intakePower);

            double turretPower = -gamepad2.right_stick_x;


            if (turretPower > 0.05) {
                turretPower = -0.4;
            } else if (turretPower < -0.05)  {
                turretPower = 0.4;
            } else {
                turretPower = 0.0;
            }

            robot.setTurretPowerGuys(turretPower);
            telemetry.addData("Turret", turretPower);

            boolean shootBoth = true;
            if (gamepad2.left_stick_y > -0.7) {

                shootBoth = false;

            }
            if (shootBoth) {

                robot.shootBothPollenAndNectarGuys(0.32);

            }
            else {

                robot.shootBothPollenAndNectarGuys(0);

            }

            if (gamepad2.circle) {

            }

            if (gamepad2.right_trigger > 0.5) {
                robot.setPollenTransition(1.0);
            }
            else {
                robot.setPollenTransition(0.0);
            }

            if (gamepad2.left_trigger > 0.5) {
                robot.setNectarTransition(1.0);
            }
            else {
                robot.setNectarTransition(0.0);
            }

            if (gamepad1.circle) {
                robot.setServoPower(1.0);
            }
            else {
                robot.setServoPower(0.0);
            }

            telemetry.addData("G2 Right Stick X", gamepad2.right_stick_x);
            telemetry.addData("G2 Left Stick Y", gamepad2.left_stick_y);

            telemetry.addData("G2 Right Trigger", gamepad2.right_trigger);
            telemetry.addData("G2 Left Trigger", gamepad2.left_trigger);

            telemetry.addData("Turret Power", turretPower);

            telemetry.update();

            // If the robot has just been sitting here for a while, make heading setpoint track any gyro drift to prevent rotating.
            if ((drive == 0) && (strafe == 0) && (yaw == 0)) {
                if (stopTime.time() > HEADING_HOLD_TIME) {
                    robot.yawController.reset(robot.getHeading());  // just keep tracking the current heading
                }
            } else {
                stopTime.reset();
            }
        }
    }
}