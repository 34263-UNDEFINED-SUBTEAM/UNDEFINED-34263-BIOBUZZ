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

@TeleOp
public class Servos_Teleop extends LinearOpMode
{



    private SimplifiedOdometryRobot_Pinpoint robot = new SimplifiedOdometryRobot_Pinpoint(this);

    @Override public void runOpMode()
    {
        // Initialize the drive hardware & Turn on telemetry
        robot.initialize(true);

        // Wait for driver to press start
        while(opModeInInit()) {
            telemetry.addData(">", "Touch Play to drive");

            // Read and display sensor data
            robot.readSensors();
            telemetry.update();
        }

        while (opModeIsActive())
        {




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
                    turretPower = 0.09;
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

            if (gamepad2.left_stick_x > 0.5) {
                robot.shootPollen(0.32);
            } else if (gamepad2.left_stick_x < -0.5) {
                robot.shootPollen(-0.32);
            } else {
                robot.shootPollen(0);
            }
            if (gamepad2.right_stick_x > 0.5) {
                robot.shootNectar(0.32);
            } else if (gamepad2.right_stick_x < -0.5) {
                robot.shootNectar(-0.32);
            } else {
                robot.shootNectar(0);
            }


            if (gamepad2.right_trigger_pressed) {
                robot.setPollenTransition(1.0);
            }
            else {
                robot.setPollenTransition(0.0);
            }

                if (gamepad2.left_trigger_pressed) {
                robot.setNectarTransition(1);
            }
            else {
                robot.setNectarTransition(0);
            }

            if (gamepad1.circle) {
                robot.setServoPower(1.0);
            }
            else {
                robot.setServoPower(0.0);
            }



        }
    }
}