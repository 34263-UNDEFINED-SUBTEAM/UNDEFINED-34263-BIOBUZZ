
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.List;

@Autonomous(name = "LA_Park_Left", group = "Autonomous")
public class LA_Park_Left extends LinearOpMode {

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    private DcMotor pollenShooter;

    private CRServo pollenTransition;
    private CRServo nectarTransition;

    private IMU imu;
    private Limelight3A limelight;

    // Shooter and transition settings
    private static final double SHOOTER_POWER = 0.75;
    private static final double POLLEN_TRANSITION_POWER = 1.0;
    private static final double NECTAR_TRANSITION_POWER = 1.0;
    private static final long SHOOTING_TIME_MS = 10000;

    // Limelight
    private static final int LIMELIGHT_PIPELINE = 0;
    private static final double MAX_RESULT_AGE_MS = 250.0;

    // Drive calibration
    private static final double TICKS_PER_INCH = 41.81;
    private static final double DRIVE_POWER = 0.25;

    // Drive safety
    private static final double DRIVE_TIMEOUT_BASE = 1.5;
    private static final double DRIVE_TIMEOUT_PER_INCH = 0.125;
    private static final long MOTOR_STALL_TIMEOUT_MS = 750;

    // IMU turning
    private static final double TURN_MAX_POWER = 0.18;
    private static final double TURN_MIN_POWER = 0.10;
    private static final double TURN_KP = 0.008;
    private static final double TURN_TOLERANCE_DEG = 2.0;
    private static final double TURN_TIMEOUT_SECONDS = 6.0;

    @Override
    public void runOpMode() {

        initializeHardware();

        telemetry.addLine("LA READY");
        telemetry.addLine("Pinpoint disabled - using Control Hub IMU");
        telemetry.addLine("1. Shooter and transitions for 10 seconds");
        telemetry.addLine("2. Drive forward 132 inches");
        telemetry.addLine("3. Turn left 90 degrees");
        telemetry.addLine("4. Drive forward 24 inches");
        telemetry.addLine("Limelight does not control movement");
        telemetry.update();

        waitForStart();

        if (!opModeIsActive()) {
            stopAll();
            return;
        }

        try {

            // STEP 1: RUN ALL THREE MECHANISMS FOR 10 SECONDS

            telemetry.addLine("RUNNING SHOOTER AND TRANSITIONS");
            telemetry.update();

            if (!runShootingMechanisms()) {
                return;
            }

            sleep(250);

            if (!opModeIsActive()) return;


            // STEP 2: DRIVE FORWARD 11 FEET

            telemetry.addLine("DRIVING FORWARD 130 INCHES");
            telemetry.update();

            if (!driveDistance(130.0)) {
                reportFailure("130-inch drive failed");
                return;
            }

            sleep(250);

            if (!opModeIsActive()) return;


            // STEP 3: TURN LEFT 90 DEGREES USING IMU

            telemetry.addLine("TURNING LEFT 90 DEGREES");
            telemetry.update();

            if (!turnLeft(90.0)) {
                reportFailure("90-degree IMU turn failed");
                return;
            }

            sleep(250);

            if (!opModeIsActive()) return;


            // STEP 4: DRIVE FORWARD 2 FEET

            telemetry.addLine("DRIVING FORWARD 23 INCHES");
            telemetry.update();

            if (!driveDistance(23.0)) {
                reportFailure("23-inch drive failed");
                return;
            }

            stopAll();

            telemetry.addLine("LA COMPLETE");
            telemetry.update();

        } finally {
            stopAll();
            limelight.stop();
        }
    }


    // HARDWARE INITIALIZATION

    private void initializeHardware() {

        frontLeft = hardwareMap.get(DcMotor.class, "front_left_drive");
        frontRight = hardwareMap.get(DcMotor.class, "front_right_drive");
        backLeft = hardwareMap.get(DcMotor.class, "back_left_drive");
        backRight = hardwareMap.get(DcMotor.class, "back_right_drive");

        pollenShooter = hardwareMap.get(DcMotor.class, "pollen_shooter");

        pollenTransition = hardwareMap.get(CRServo.class, "pollen_transition");
        nectarTransition = hardwareMap.get(CRServo.class, "nectar_transition");

        imu = hardwareMap.get(IMU.class, "imu");

        limelight = hardwareMap.get(Limelight3A.class, "limelight");


        // DRIVE MOTOR DIRECTIONS

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);

        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        setDriveZeroPowerBehavior();
        setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);


        // SHOOTER AND TRANSITIONS

        pollenShooter.setPower(0);
        pollenShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        pollenTransition.setPower(0);
        nectarTransition.setPower(0);


        // CONTROL HUB IMU
        // Hub mounting: Logo RIGHT, USB UP

        RevHubOrientationOnRobot orientation =
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP
                );

        imu.initialize(new IMU.Parameters(orientation));
        imu.resetYaw();


        // LIMELIGHT

        limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
        limelight.start();

        stopAll();
    }


    // RUN SHOOTER AND BOTH TRANSITIONS FOR 10 SECONDS

    private boolean runShootingMechanisms() {

        long startTime = System.currentTimeMillis();

        pollenShooter.setPower(SHOOTER_POWER);
        pollenTransition.setPower(POLLEN_TRANSITION_POWER);
        nectarTransition.setPower(NECTAR_TRANSITION_POWER);

        while (opModeIsActive()) {

            long elapsed = System.currentTimeMillis() - startTime;

            if (elapsed >= SHOOTING_TIME_MS) {
                break;
            }

            telemetry.addLine("SHOOTING");
            telemetry.addData("Shooter power", "75 percent");
            telemetry.addData("Pollen transition", "Running");
            telemetry.addData("Nectar transition", "Running");

            telemetry.addData(
                    "Time remaining",
                    "%.1f seconds",
                    (SHOOTING_TIME_MS - elapsed) / 1000.0
            );

            addLimelightTelemetry();

            telemetry.update();

            idle();
        }

        stopShootingMechanisms();

        return opModeIsActive();
    }


    // APRILTAG DETECTION

    private boolean hasAprilTag() {

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            return false;
        }

        if (limelight.getTimeSinceLastUpdate() > MAX_RESULT_AGE_MS) {
            return false;
        }

        List<LLResultTypes.FiducialResult> fiducials =
                result.getFiducialResults();

        return fiducials != null && !fiducials.isEmpty();
    }


    private void addLimelightTelemetry() {

        LLResult result = limelight.getLatestResult();

        boolean visible = hasAprilTag();

        telemetry.addData(
                "Limelight",
                visible ? "AprilTag detected" : "No AprilTag"
        );

        if (visible && result != null) {
            telemetry.addData(
                    "AprilTags found",
                    result.getFiducialResults().size()
            );
        }
    }


    // SHOOTER AND TRANSITION CONTROL

    private void stopShootingMechanisms() {

        pollenShooter.setPower(0);
        pollenTransition.setPower(0);
        nectarTransition.setPower(0);
    }


    // ENCODER-BASED DRIVE
    // Positive inches = forward
    // Negative inches = reverse

    private boolean driveDistance(double inches) {

        if (inches == 0) {
            stopDrive();
            return true;
        }

        DcMotor[] motors = getDriveMotors();

        int targetTicks = (int) Math.round(inches * TICKS_PER_INCH);

        int[] lastPositions = new int[4];
        long[] lastProgressTimes = new long[4];

        long startTime = System.currentTimeMillis();

        double timeoutSeconds =
                DRIVE_TIMEOUT_BASE + Math.abs(inches) * DRIVE_TIMEOUT_PER_INCH;

        for (int i = 0; i < motors.length; i++) {

            int current = motors[i].getCurrentPosition();

            motors[i].setTargetPosition(current + targetTicks);

            lastPositions[i] = current;
            lastProgressTimes[i] = startTime;

            motors[i].setMode(DcMotor.RunMode.RUN_TO_POSITION);
        }

        for (DcMotor motor : motors) {
            motor.setPower(DRIVE_POWER);
        }

        boolean successful = false;

        while (opModeIsActive() && anyMotorBusy(motors)) {

            long now = System.currentTimeMillis();

            double elapsed = (now - startTime) / 1000.0;

            if (elapsed >= timeoutSeconds) {
                telemetry.addLine("DRIVE TIMEOUT - STOPPING");
                telemetry.update();
                break;
            }

            boolean stalled = false;

            for (int i = 0; i < motors.length; i++) {

                int current = motors[i].getCurrentPosition();

                if (Math.abs(current - lastPositions[i]) >= 2) {

                    lastPositions[i] = current;
                    lastProgressTimes[i] = now;

                } else if (motors[i].isBusy()
                        && now - lastProgressTimes[i] > MOTOR_STALL_TIMEOUT_MS) {

                    stalled = true;
                }
            }

            if (stalled) {
                telemetry.addLine("MOTOR STALL DETECTED - STOPPING");
                telemetry.update();
                break;
            }

            telemetry.addData("Drive distance", "%.1f inches", inches);
            telemetry.addData("Target ticks", targetTicks);

            telemetry.addData("FL position", motors[0].getCurrentPosition());
            telemetry.addData("FR position", motors[1].getCurrentPosition());
            telemetry.addData("BL position", motors[2].getCurrentPosition());
            telemetry.addData("BR position", motors[3].getCurrentPosition());

            telemetry.addData(
                    "Elapsed",
                    "%.2f / %.2f seconds",
                    elapsed,
                    timeoutSeconds
            );

            addLimelightTelemetry();

            telemetry.update();

            idle();
        }

        if (opModeIsActive() && !anyMotorBusy(motors)) {
            successful = true;
        }

        stopDrive();
        setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);

        return successful;
    }


    // IMU-BASED LEFT TURN

    private boolean turnLeft(double degrees) {

        imu.resetYaw();

        double targetHeading = degrees;

        double startTime = getRuntime();

        int settledLoops = 0;

        while (opModeIsActive()) {

            YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();

            double currentHeading = angles.getYaw(AngleUnit.DEGREES);

            double error = normalizeDegrees(targetHeading - currentHeading);

            if (Math.abs(error) <= TURN_TOLERANCE_DEG) {

                settledLoops++;
                stopDrive();

                if (settledLoops >= 5) {
                    return true;
                }

            } else {
                settledLoops = 0;
            }

            if (getRuntime() - startTime > TURN_TIMEOUT_SECONDS) {
                stopDrive();
                return false;
            }

            double turnPower = clip(
                    error * TURN_KP,
                    -TURN_MAX_POWER,
                    TURN_MAX_POWER
            );

            if (Math.abs(error) > TURN_TOLERANCE_DEG
                    && Math.abs(turnPower) < TURN_MIN_POWER) {

                turnPower = Math.signum(error) * TURN_MIN_POWER;
            }

            setDrivePower(
                    -turnPower,
                    turnPower,
                    -turnPower,
                    turnPower
            );

            telemetry.addData("Target heading", "%.2f", targetHeading);
            telemetry.addData("Current heading", "%.2f", currentHeading);
            telemetry.addData("Turn error", "%.2f", error);

            addLimelightTelemetry();

            telemetry.update();

            idle();
        }

        stopDrive();
        return false;
    }


    // DRIVE HELPERS

    private DcMotor[] getDriveMotors() {

        return new DcMotor[]{
                frontLeft,
                frontRight,
                backLeft,
                backRight
        };
    }


    private boolean anyMotorBusy(DcMotor[] motors) {

        for (DcMotor motor : motors) {
            if (motor.isBusy()) {
                return true;
            }
        }

        return false;
    }


    private void setDriveMode(DcMotor.RunMode mode) {

        frontLeft.setMode(mode);
        frontRight.setMode(mode);
        backLeft.setMode(mode);
        backRight.setMode(mode);
    }


    private void setDriveZeroPowerBehavior() {

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }


    private void setDrivePower(
            double fl,
            double fr,
            double bl,
            double br) {

        double max = Math.max(
                1.0,
                Math.max(
                        Math.max(Math.abs(fl), Math.abs(fr)),
                        Math.max(Math.abs(bl), Math.abs(br))
                )
        );

        frontLeft.setPower(fl / max);
        frontRight.setPower(fr / max);
        backLeft.setPower(bl / max);
        backRight.setPower(br / max);
    }


    private double normalizeDegrees(double angle) {

        while (angle > 180.0) {
            angle -= 360.0;
        }

        while (angle < -180.0) {
            angle += 360.0;
        }

        return angle;
    }


    private double clip(double value, double min, double max) {

        return Math.max(min, Math.min(max, value));
    }


    // STOP AND FAILURE HANDLING

    private void reportFailure(String message) {

        stopAll();

        telemetry.addLine(message);
        telemetry.addLine("All mechanisms stopped.");
        telemetry.update();
    }


    private void stopDrive() {

        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }


    private void stopAll() {

        stopDrive();

        if (pollenShooter != null) {
            pollenShooter.setPower(0);
        }

        if (pollenTransition != null) {
            pollenTransition.setPower(0);
        }

        if (nectarTransition != null) {
            nectarTransition.setPower(0);
        }
    }
}
