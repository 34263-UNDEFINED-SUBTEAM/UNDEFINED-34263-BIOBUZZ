package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

@Autonomous(name = "Testing Movement for New Bot") //THIS IS NOT DONE!! In editing, please don't change
public class Mechanical_Movement_Test extends OpMode {
    private DcMotor leftFrontDrive;     //  control the left front drive wheel
    private DcMotor rightFrontDrive;    //  control the right front drive wheel
    private DcMotor leftBackDrive;      //  control the left back drive wheel
    private DcMotor rightBackDrive;     //  control the right back drive wheel
    private IMU imu;
    int state;


    @Override
    public void init() {
        leftFrontDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "back_right_drive");
        state = 0;
        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot RevOrientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD //CHANGE
        );
        rightFrontDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftFrontDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightBackDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftBackDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        imu.initialize(new IMU.Parameters(RevOrientation));
        ElapsedTime timeout = new ElapsedTime();
        timeout.reset();
    }

    public double getHeading() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }
    public void forward(int position) {
        // Code to move the arm to the given position
        leftFrontDrive.setPower(1.0);
        rightBackDrive.setPower(1.0);
        leftBackDrive.setPower(1.0);
        rightFrontDrive.setPower(1.0);
        getRuntime();
        if (time > 20) {
            leftFrontDrive.setPower(0.0);
            rightBackDrive.setPower(0.0);
            leftBackDrive.setPower(0.0);
            rightFrontDrive.setPower(0.0);
        }

    }
    @Override
    public void loop() {
        telemetry.addData("current state", state);

//        switch (state) {
////            telemetry.addData("Robot Step 1:", "Move Forward 120 Inches");
//////            case 0:
//////                if (forward(5);){
//////                state = 1;
//////            }
//////                break;
//            case 1:
//                telemetry.addData("Robot Step 2:", "Turn Left 90");
//                if (turnLeft){
//                    state = 2;
//                }
//                break;
//            case 2:
//                telemetry.addData("Robot Step 3:", "Strafe Left 120 Inches");
//                if (strafeLeft){
//                    state = 3;
//                }
//                break;
//            case 3:
//                telemetry.addData("Robot Step 4:", "Turn Right 90 Degrees");
//                if (turnRight){
//                    state = 4;
//                }
//                break;
//            case 4:
//                telemetry.addData("Robot Step 5:", "Strafe Right 120 Inches");
//                if (strafeRight){
//                    state = 5;
//                }
//                break;
//            case 5:
//                telemetry.addData("Robot Step 6", "Move forward 120 Inches");
//                if (forward){
//                    state = 6;
//                }
//                break;
//            case 6:
//                telemetry.addData("Robot Step 7 - Final Step:", "Move Backward 120 Inches");
//                if (backward){
//                    state = 0;
//                }
//            default:
//                //this is when all the other states don't run
//                telemetry.addLine("Code is Finished");
//                stop();
        }

    }

