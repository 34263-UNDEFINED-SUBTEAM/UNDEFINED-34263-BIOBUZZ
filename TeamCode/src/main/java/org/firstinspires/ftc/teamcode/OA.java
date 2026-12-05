
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Autonomous(name = "OA", group = "Autonomous")
public class OA extends LinearOpMode {

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;
    private DcMotor pollenShooter;

    private GoBildaPinpointDriver pinpoint;

    // Shooter
    private static final double SHOOTER_POWER = 0.50;
    private static final long SHOOTER_TIME_MS = 10000;

    // Drive calibration
    private static final double TICKS_PER_INCH = 41.81;
    private static final double DRIVE_POWER = 0.25;

    // Safety limits
    private static final double DRIVE_TIMEOUT_BASE = 1.5;
    private static final double DRIVE_TIMEOUT_PER_INCH = 0.125;
    private static final long MOTOR_STALL_TIMEOUT_MS = 750;

    // Turning
    private static final double TURN_MAX_POWER = 0.18;
    private static final double TURN_MIN_POWER = 0.10;
    private static final double TURN_KP = 0.008;
    private static final double TURN_TOLERANCE_DEG = 2.0;
    private static final double TURN_TIMEOUT_SECONDS = 4.5;

    // Pinpoint offsets
    private static final double X_OFFSET_MM = 0.0;
    private static final double Y_OFFSET_MM = 0.0;

    @Override
    public void runOpMode() {


        initializeHardware();

        telemetry.addLine("OA READY");
        telemetry.addLine("1. Pollen shooter: 50% for 10 seconds");
        telemetry.addLine("2. Forward 16 inches");
        telemetry.addLine("3. Turn left 75 degrees");
        telemetry.addLine("4. Forward 48 inches");
        telemetry.addLine("Drive movement uses motor encoders.");
        telemetry.update();

        waitForStart();

        if (!opModeIsActive()) {
            stopAll();
            return;
        }

        try {

            // STEP 1: SHOOTER
            telemetry.addLine("RUNNING POLLEN SHOOTER");
            telemetry.update();

            pollenShooter.setPower(SHOOTER_POWER);

            long shooterStart = System.currentTimeMillis();

            while (opModeIsActive()
                    && System.currentTimeMillis() - shooterStart
                    < SHOOTER_TIME_MS) {

                double elapsed =
                        (System.currentTimeMillis() - shooterStart) / 1000.0;

                telemetry.addData("Shooter power", "50 percent");
                telemetry.addData("Elapsed", "%.1f / 10 seconds", elapsed);
                telemetry.update();

                idle();
            }

            pollenShooter.setPower(0);
            stopDrive();

            if (!opModeIsActive()) return;

            sleep(250);

            // STEP 2: FORWARD 16 INCHES
            telemetry.addLine("DRIVING FORWARD 16 INCHES");
            telemetry.update();

            if (!driveForward(16.0)) {
                reportFailure("16-inch drive failed");
                return;
            }

            stopDrive();
            sleep(250);

            if (!opModeIsActive()) return;

            // STEP 3: TURN LEFT 75 DEGREES
            telemetry.addLine("TURNING LEFT 75 DEGREES");
            telemetry.update();

            if (!turnLeft(75.0)) {
                reportFailure("75-degree turn failed");
                return;
            }

            stopDrive();
            sleep(250);

            if (!opModeIsActive()) return;

            // STEP 4: FORWARD 48 INCHES
            telemetry.addLine("DRIVING FORWARD 48 INCHES");
            telemetry.update();

            if (!driveForward(48.0)) {
                reportFailure("48-inch drive failed");
                return;
            }

            stopDrive();

            telemetry.addLine("OA COMPLETE");
            telemetry.update();

        } finally {
            stopAll();
        }
    }

    private void initializeHardware() {

        frontLeft = hardwareMap.get(
                DcMotor.class, "front_left_drive");

        frontRight = hardwareMap.get(
                DcMotor.class, "front_right_drive");

        backLeft = hardwareMap.get(
                DcMotor.class, "back_left_drive");

        backRight = hardwareMap.get(
                DcMotor.class, "back_right_drive");

        pollenShooter = hardwareMap.get(
                DcMotor.class, "pollen_shooter");

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class, "pinpoint");

        // Drive motor directions
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);

        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        setDriveZeroPowerBehavior();

        setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);

        pollenShooter.setPower(0);
        pollenShooter.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        // Pinpoint configuration
        pinpoint.setOffsets(
                X_OFFSET_MM,
                Y_OFFSET_MM,
                DistanceUnit.MM);

        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);

        pinpoint.resetPosAndIMU();

        for (int i = 0; i < 20; i++) {
            pinpoint.update();
            sleep(20);
        }

        stopAll();
    }

    // Encoder-based straight-line movement
    private boolean driveForward(double inches) {

        if (inches <= 0) {
            stopDrive();
            return false;
        }

        DcMotor[] motors = getDriveMotors();

        int targetTicks = (int) Math.round(
                inches * TICKS_PER_INCH);

        int[] targetPositions = new int[4];
        int[] lastPositions = new int[4];
        long[] lastProgressTimes = new long[4];

        long startTime = System.currentTimeMillis();

        double timeoutSeconds =
                DRIVE_TIMEOUT_BASE + inches * DRIVE_TIMEOUT_PER_INCH;

        // Set each motor's individual target
        for (int i = 0; i < motors.length; i++) {

            int current = motors[i].getCurrentPosition();

            targetPositions[i] = current + targetTicks;
            lastPositions[i] = current;
            lastProgressTimes[i] = startTime;

            motors[i].setTargetPosition(targetPositions[i]);
            motors[i].setMode(DcMotor.RunMode.RUN_TO_POSITION);
        }

        // Apply equal power to all four motors
        for (DcMotor motor : motors) {
            motor.setPower(DRIVE_POWER);
        }

        boolean successful = false;

        while (opModeIsActive() && anyMotorBusy(motors)) {

            long now = System.currentTimeMillis();

            // Check for timeout
            double elapsed =
                    (now - startTime) / 1000.0;

            if (elapsed >= timeoutSeconds) {
                telemetry.addLine("DRIVE TIMEOUT - STOPPING");
                telemetry.update();
                break;
            }

            boolean stalled = false;

            // Check each motor for encoder progress
            for (int i = 0; i < motors.length; i++) {

                int current = motors[i].getCurrentPosition();

                if (Math.abs(current - lastPositions[i]) >= 2) {

                    lastPositions[i] = current;
                    lastProgressTimes[i] = now;

                } else if (motors[i].isBusy()
                        && now - lastProgressTimes[i]
                        > MOTOR_STALL_TIMEOUT_MS) {

                    stalled = true;
                }
            }

            if (stalled) {
                telemetry.addLine("MOTOR STALL DETECTED - STOPPING");
                telemetry.update();
                break;
            }

            telemetry.addData("Movement", "Forward %.1f inches", inches);
            telemetry.addData("Target ticks", targetTicks);
            telemetry.addData("FL position", motors[0].getCurrentPosition());
            telemetry.addData("FR position", motors[1].getCurrentPosition());
            telemetry.addData("BL position", motors[2].getCurrentPosition());
            telemetry.addData("BR position", motors[3].getCurrentPosition());
            telemetry.addData("Elapsed", "%.2f / %.2f seconds",
                    elapsed, timeoutSeconds);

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

    // Pinpoint-based left turn
    private boolean turnLeft(double degrees) {

        pinpoint.update();

        double startHeading =
                pinpoint.getHeading(AngleUnit.DEGREES);

        double targetHeading = startHeading + degrees;

        double startTime = getRuntime();
        int settledLoops = 0;

        while (opModeIsActive()) {

            pinpoint.update();

            double currentHeading =
                    pinpoint.getHeading(AngleUnit.DEGREES);

            double error = normalizeDegrees(
                    targetHeading - currentHeading);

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
                    TURN_MAX_POWER);

            if (Math.abs(error) > TURN_TOLERANCE_DEG
                    && Math.abs(turnPower) < TURN_MIN_POWER) {

                turnPower =
                        Math.signum(error) * TURN_MIN_POWER;
            }

            setDrivePower(
                    -turnPower,
                    turnPower,
                    -turnPower,
                    turnPower);

            telemetry.addData("Target heading", "%.2f", targetHeading);
            telemetry.addData("Current heading", "%.2f", currentHeading);
            telemetry.addData("Turn error", "%.2f", error);
            telemetry.update();

            idle();
        }

        stopDrive();
        return false;
    }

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

        frontLeft.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        frontRight.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        backLeft.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        backRight.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);
    }

    private void setDrivePower(
            double fl, double fr, double bl, double br) {

        double max = Math.max(
                1.0,
                Math.max(
                        Math.max(Math.abs(fl), Math.abs(fr)),
                        Math.max(Math.abs(bl), Math.abs(br))));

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

    private void reportFailure(String message) {

        stopAll();

        telemetry.addLine(message);
        telemetry.addLine("All motors stopped.");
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
    }
}
