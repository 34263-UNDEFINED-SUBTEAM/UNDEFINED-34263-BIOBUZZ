/* Created by Phil Malone. 2023.
    This class illustrates my simplified Odometry Strategy.
    It implements basic straight line motions but with heading and drift controls to limit drift.
    See the readme for a link to a video tutorial explaining the operation and limitations of the code.
 */

// problem

package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;



/*
 * This OpMode illustrates a teleop OpMode for an Omni robot.
 * An external "Robot" class is used to manage all motor/sensor interfaces, and to assist driving functions.
 * The IMU gyro is used to stabilize the heading when the operator is not requesting a turn.
 */

@TeleOp(name ="shooter teleop from em")
public class ShooterTeleOp extends LinearOpMode
{
    // local parameters
    ElapsedTime stopTime   = new ElapsedTime();  // Use for timeouts.
    boolean autoHeading    = false; // used to indicate when heading should be locked.
    // Create an instance of the sensor

    // get an instance of the "Robot" class.

    double endGameStart;
    boolean isEndGame;

    private SimplifiedOdometryRobot_Pinpoint robot = new SimplifiedOdometryRobot_Pinpoint(this);

    @Override public void runOpMode()
    {
        // Initialize the drive hardware & Turn on telemetry
        robot.initialize(true);

        // Wait for driver to press start
        while(opModeInInit()) {
            telemetry.addData(">", "touch play to start!!");
            // Read and display sensor data
            robot.readSensors();
            telemetry.update();
        }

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

            double turretPower;

            if (gamepad2.dpadRightWasPressed()) {
                turretPower = -0.5;
            }
            else {
                turretPower = 0;
            }

            if (gamepad2.dpadLeftWasPressed()) {
                turretPower = 0.5;
            }
            else {
                turretPower = 0;
            }


            robot.setTurretPowerGuys(turretPower);
            telemetry.addData("Turret", turretPower);

            if (gamepad2.left_stick_y < -0.5) {
                robot.shootPollen(0.5);
            } else {
                robot.shootPollen(0);
            }
            if (gamepad2.right_stick_y < -0.5) {
                robot.shootNectar(0.32);
            } else {
                robot.shootNectar(0);
            }

            if (gamepad2.left_trigger > 0.5) {
                robot.setPollenTransition(-1.0);
            }
            else {
                robot.setPollenTransition(0.0);
            }

            if (gamepad2.right_trigger > 0.5) {
                robot.setNectarTransition(-1.0);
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

            if (endGameStart >= getRuntime() && !isEndGame) {
                gamepad1.rumbleBlips(3);
                gamepad2.rumbleBlips(3);
                isEndGame = true;
            }
        }
    }