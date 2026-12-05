/* Created by Phil Malone. 2023.
    This class illustrates my simplified Odometry Strategy.
    It implements basic straight line motions but with heading and drift controls to limit drift.
    See the readme for a link to a video tutorial explaining the operation and limitations of the code.
 */

// problem

package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;


/*
 * This OpMode illustrates a teleop OpMode for an Omni robot.
 * An external "Robot" class is used to manage all motor/sensor interfaces, and to assist driving functions.
 * The IMU gyro is used to stabilize the heading when the operator is not requesting a turn.
 */

@TeleOp(name ="Tele-Op...Limelight")
public class  Limelight_Tele_Op extends LinearOpMode
{
    final double SAFE_DRIVE_SPEED   = 1.0 ; // Adjust this to your robot and your driver.  Slower usually means more accuracy.  Max value = 1.0
    final double SAFE_STRAFE_SPEED  = 1.0 ; // Adjust this to your robot and your driver.  Slower usually means more accuracy.  Max value = 1.0
    final double SAFE_YAW_SPEED     = 0.5 ; // Adjust this to your robot and your driver.  Slower usually means more accuracy.  Max value = 1.0
    final double HEADING_HOLD_TIME  = 8.0 ; // How long to hold heading once all driver input stops. (This Avoids effects of Gyro Drift)



// Inside your initialization method:

    // local parameters
    ElapsedTime stopTime   = new ElapsedTime();  // Use for timeouts.
    boolean autoHeading    = false; // used to indicate when heading should be locked.
 // Create an instance of the sensor

    // get an instance of the "Robot" class.


    private SimplifiedOdometryRobot_Pinpoint robot = new SimplifiedOdometryRobot_Pinpoint(this);
    private Limelight3A limelight;
    private IMU imu;

    private CRServo myServo;


    @Override public void runOpMode()
    {
        // Initialize the drive hardware & Turn on telemetry
        robot.initialize(true);
        imu = hardwareMap.get(IMU.class, "imu");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        limelight.pipelineSwitch(0); // CHANGE!!
        RevHubOrientationOnRobot revHubOrientationOnRobot = new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD);
        imu.initialize(new IMU.Parameters(revHubOrientationOnRobot));
        // Read and display sensor data
        limelight.start();
        myServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        myServo = hardwareMap.get(CRServo.class, "right_intake_servo");
        // If your servo is a continuous rotation servo:
        myServo.setPower(0);

        // OR if it's a standard positional servo (0.0 to 1.0):
        // myServo.setPosition(power);


        // Wait for driver to press start
        while(opModeInInit()) {
            telemetry.addData(">", "Touch Play to drive");

            robot.readSensors();
            telemetry.update();


        }
// The method you are calling:


        while (opModeIsActive())
        {
            robot.readSensors();
            // Allow the driver to reset the gyro by pressing both small gamepad buttons



            if(gamepad1.options && gamepad1.share){
                robot.resetHeading();
                robot.resetOdometry();
            }

            // read joystick values and scale according to limits set at top of this file
            double drive  = gamepad1.left_stick_y * SAFE_DRIVE_SPEED;      //  Fwd/back on left stick
            double strafe = 0;
            double yaw    = (gamepad1.right_trigger - gamepad1.left_trigger) * SAFE_YAW_SPEED;       //  Rotate on right stick
            double intake = gamepad1.right_stick_x; // intake


            //  OR... For special conditions, Use the DPAD to make pure original motions
            if (gamepad1.left_bumper) {
                strafe = SAFE_STRAFE_SPEED / 2.0;
            } else if (gamepad1.right_bumper) {
                strafe = -SAFE_STRAFE_SPEED / 2.0;
            } else if (gamepad1.left_stick_y > 0.2) {
                drive = -SAFE_DRIVE_SPEED / 2.0;
            } else if (gamepad1.left_stick_y < -0.2) {
                drive = SAFE_STRAFE_SPEED / 2.0;
            }

            //imu
            YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
            limelight.updateRobotOrientation(orientation.getYaw());
            LLResult llResult = limelight.getLatestResult();
            if (llResult != null & llResult.isValid()) {
                Pose3D botPose = llResult.getBotpose_MT2();
                telemetry.addData("Target X", llResult.getTx());
                telemetry.addData("Target Y", llResult.getTy());
                telemetry.addData("Target Area", llResult.getTa());
                telemetry.addData("Bot Pose", botPose.toString());
                telemetry.addData("Yaw", botPose.getOrientation().getYaw());
                double targetOffsetAngle_Vertical = llResult.getTy();
                // how many degrees back is your limelight rotated from perfectly vertical?
                double limelightMountAngleDegrees = 25.0; //CHANGE!!!

                // distance from the center of the Limelight lens to the floor
                double limelightLensHeightInches = 20.0; //CHANGE!!!

                // distance from the target to the floor
                double goalHeightInches = 60.0; //CHANGE!!!

                double angleToGoalDegrees = limelightMountAngleDegrees + targetOffsetAngle_Vertical;
                double angleToGoalRadians = angleToGoalDegrees * (3.14159 / 180.0);
                //calculate distance
                double distanceFromLimelightToGoalInches = (goalHeightInches - limelightLensHeightInches) / Math.tan(angleToGoalRadians);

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
                    intakePower = 0.05;
                } else if (Math.abs(intakePower) < 0.04) {
                    intakePower = 0.07;
                }
            }

            robot.setIntakePower(intakePower);
            telemetry.addData("Intake", intakePower);

            double turretPower = -gamepad2.right_stick_x;
            if (Math.abs(turretPower) < 0.05) {
                if (Math.abs(turretPower) < 0.01) {
                    turretPower = 0.0;
                }
                if (Math.abs(turretPower) < 0.02) {
                    turretPower = 0.02;
                }
                if (Math.abs(turretPower) < 0.03) {
                    turretPower = 0.05;
                }
                if (Math.abs(turretPower) < 0.04) {
                    turretPower = 0.07;
                }
            }

            robot.setTurretPowerGuys(turretPower);
            telemetry.addData("Turret", turretPower);

            boolean shootBoth = true;
            if (gamepad2.left_stick_y < 0.7) {

                shootBoth = false;

            }
            if (shootBoth) {

                robot.shootBothPollenAndNectarGuys(1);

            }
            else {

                robot.shootBothPollenAndNectarGuys(0);

            }


            if (gamepad2.right_trigger_pressed) {
                robot.setPollenPower(1.0);
            }
            else {
                robot.setPollenPower(0.0);
            }

            if (gamepad2.left_trigger_pressed) {
                robot.setNectarPower(1);
            }
            else {
                robot.setNectarPower(0);
            }

            if (gamepad1.circle) {
                robot.setServoPower(1.0);
            }
            else {
                robot.setServoPower(0.0);
            }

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
