
package org.firstinspires.ftc.teamcode.Code_Backups;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "GT", group = "TeleOp")
public class GT extends LinearOpMode {

    // Drive motors
    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    // Mechanisms
    private DcMotor intake;
    private Servo flowerRelease;
    private Servo hood;

    // Drive settings
    private static final double TURN_SPEED = 0.65;
    private static final double STRAFE_SPEED = 0.75;

    // Servo positions
    // Assumes standard 180-degree servo travel.
    private static final double FLOWER_RELEASE_POSITION = 0.0;

    private static final double HOOD_CENTER = 0.5;
    private static final double HOOD_LEFT = 0.1389;
    private static final double HOOD_RIGHT = 0.8611;

    // Intake
    private static final double INTAKE_POWER = 1.0;

    private boolean intakeOn = false;
    private boolean previousCircle = false;
    private boolean previousX = false;

    @Override
    public void runOpMode() {

        // =====================================
        // HARDWARE INITIALIZATION
        // =====================================

        frontLeft = hardwareMap.get(
                DcMotor.class, "front_left_drive");

        frontRight = hardwareMap.get(
                DcMotor.class, "front_right_drive");

        backLeft = hardwareMap.get(
                DcMotor.class, "back_left_drive");

        backRight = hardwareMap.get(
                DcMotor.class, "back_right_drive");

        intake = hardwareMap.get(
                DcMotor.class, "intake");

        flowerRelease = hardwareMap.get(
                Servo.class, "flower_release");

        hood = hardwareMap.get(
                Servo.class, "hood");

        // =====================================
        // MOTOR DIRECTIONS
        // =====================================

        frontLeft.setDirection(
                DcMotorSimple.Direction.REVERSE);

        backLeft.setDirection(
                DcMotorSimple.Direction.REVERSE);

        frontRight.setDirection(
                DcMotorSimple.Direction.FORWARD);

        backRight.setDirection(
                DcMotorSimple.Direction.FORWARD);

        // =====================================
        // MOTOR CONFIGURATION
        // =====================================

        frontLeft.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        frontRight.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        backLeft.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        backRight.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        frontLeft.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        frontRight.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        backLeft.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        backRight.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setPower(0);

        // =====================================
        // SERVO INITIALIZATION
        // =====================================

        flowerRelease.setPosition(0.5);
        hood.setPosition(HOOD_CENTER);

        telemetry.addLine("GT Initialized");
        telemetry.addLine("Waiting for start...");
        telemetry.update();

        waitForStart();

        // =====================================
        // MAIN TELEOP LOOP
        // =====================================

        while (opModeIsActive()) {

            // DRIVE FORWARD / BACKWARD
            double forward = -gamepad1.left_stick_y;

            // TURNING WITH TRIGGERS
            double turn =
                    (gamepad1.right_trigger
                            - gamepad1.left_trigger)
                            * TURN_SPEED;

            // STRAFING WITH BUMPERS
            double strafe = 0;

            if (gamepad1.left_bumper) {
                strafe = -STRAFE_SPEED;
            }

            if (gamepad1.right_bumper) {
                strafe = STRAFE_SPEED;
            }

            // MECANUM DRIVE CALCULATIONS
            double frontLeftPower =
                    forward + strafe - turn;

            double frontRightPower =
                    forward - strafe + turn;

            double backLeftPower =
                    forward - strafe - turn;

            double backRightPower =
                    forward + strafe + turn;

            // NORMALIZE MOTOR POWERS
            double maxPower = Math.max(
                    1.0,
                    Math.max(
                            Math.abs(frontLeftPower),
                            Math.max(
                                    Math.abs(frontRightPower),
                                    Math.max(
                                            Math.abs(backLeftPower),
                                            Math.abs(backRightPower)
                                    )
                            )
                    )
            );

            frontLeftPower /= maxPower;
            frontRightPower /= maxPower;
            backLeftPower /= maxPower;
            backRightPower /= maxPower;

            // APPLY DRIVE POWERS
            frontLeft.setPower(frontLeftPower);
            frontRight.setPower(frontRightPower);
            backLeft.setPower(backLeftPower);
            backRight.setPower(backRightPower);

            // =====================================
            // INTAKE TOGGLE
            // =====================================

            // B corresponds to Circle on controllers
            // using the PlayStation-style mapping.
            boolean circlePressed = gamepad1.b;

            if (circlePressed && !previousCircle) {
                intakeOn = !intakeOn;
            }

            previousCircle = circlePressed;

            intake.setPower(
                    intakeOn ? INTAKE_POWER : 0.0);

            // =====================================
            // FLOWER RELEASE
            // =====================================

            boolean xPressed = gamepad1.x;

            if (xPressed && !previousX) {
                flowerRelease.setPosition(
                        FLOWER_RELEASE_POSITION);
            }

            previousX = xPressed;

            // =====================================
            // HOOD CONTROL
            // =====================================

            if (gamepad1.dpad_right) {
                hood.setPosition(HOOD_RIGHT);
            }

            if (gamepad1.dpad_up) {
                hood.setPosition(HOOD_CENTER);
            }

            if (gamepad1.dpad_left) {
                hood.setPosition(HOOD_LEFT);
            }

            // =====================================
            // TELEMETRY
            // =====================================

            telemetry.addData("Program", "GT");

            telemetry.addData(
                    "Forward", "%.2f", forward);

            telemetry.addData(
                    "Turn", "%.2f", turn);

            telemetry.addData(
                    "Strafe", "%.2f", strafe);

            telemetry.addData(
                    "Intake",
                    intakeOn ? "ON" : "OFF");

            telemetry.addData(
                    "Hood Position",
                    "%.3f",
                    hood.getPosition());

            telemetry.addData(
                    "Flower Release Position",
                    "%.3f",
                    flowerRelease.getPosition());

            telemetry.update();
        }

        // =====================================
        // STOP ALL MOTORS
        // =====================================

        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);

        intake.setPower(0);
    }
}
