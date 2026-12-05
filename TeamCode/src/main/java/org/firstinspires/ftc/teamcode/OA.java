
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.List;

@Autonomous(name = "OA", group = "Autonomous")
public class OA extends LinearOpMode {

    // DRIVE MOTORS
    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    // SHOOTER
    private DcMotor pollenShooter;

    // CONTINUOUS ROTATION TRANSITION SERVOS
    private CRServo pollenTransition;
    private CRServo nectarTransition;

    // SENSORS
    private GoBildaPinpointDriver pinpoint;
    private Limelight3A limelight;

    // SHOOTER SETTINGS
    private static final double SHOOTER_POWER = 0.50;

    // CR SERVO SETTINGS
    // Positive power is the assumed forward direction.
    // Reverse the sign if a servo spins in the wrong direction.
    private static final double POLLEN_TRANSITION_POWER = 1.0;
    private static final double NECTAR_TRANSITION_POWER = 1.0;

    // LIMELIGHT SETTINGS
    private static final int LIMELIGHT_PIPELINE = 0;
    private static final long REQUIRED_VISIBLE_TIME_MS = 20000;
    private static final double MAX_RESULT_AGE_MS = 250.0;

    // DRIVE CALIBRATION
    private static final double TICKS_PER_INCH = 41.81;
    private static final double DRIVE_POWER = 0.25;

    // DRIVE SAFETY
    private static final double DRIVE_TIMEOUT_BASE = 1.5;
    private static final double DRIVE_TIMEOUT_PER_INCH = 0.125;
    private static final long MOTOR_STALL_TIMEOUT_MS = 750;

    // TURNING
    private static final double TURN_MAX_POWER = 0.18;
    private static final double TURN_MIN_POWER = 0.10;
    private static final double TURN_KP = 0.008;
    private static final double TURN_TOLERANCE_DEG = 2.0;
    private static final double TURN_TIMEOUT_SECONDS = 4.5;

    // PINPOINT OFFSETS
    private static final double X_OFFSET_MM = 0.0;
    private static final double Y_OFFSET_MM = 0.0;

    @Override
    public void runOpMode() {

        initializeHardware();

        telemetry.addLine("OA READY");
        telemetry.addLine("1. Forward 72 inches");
        telemetry.addLine("2. Turn left 90 degrees");
        telemetry.addLine("3. Reverse 12 inches");
        telemetry.addLine("4. Shoot for 20 seconds of AprilTag visibility");
        telemetry.addLine("5. Forward 120 inches");
        telemetry.addLine("6. Turn left 90 degrees");
        telemetry.addLine("7. Forward 48 inches");
        telemetry.update();

        waitForStart();

        if (!opModeIsActive()) {
            stopAll();
            return;
        }

        try {

            // STEP 1: FORWARD 72 INCHES

            telemetry.addLine("DRIVING FORWARD 72 INCHES");
            telemetry.update();

            if (!driveDistance(72.0)) {
                reportFailure("72-inch drive failed");
                return;
            }

            sleep(250);

            if (!opModeIsActive()) return;


            // STEP 2: TURN LEFT 90 DEGREES

            telemetry.addLine("TURNING LEFT 90 DEGREES");
            telemetry.update();

            if (!turnLeft(90.0)) {
                reportFailure("First 90-degree turn failed");
                return;
            }

            sleep(250);

            if (!opModeIsActive()) return;


            // STEP 3: REVERSE 12 INCHES
            // Position the robot against the wall.

            telemetry.addLine("REVERSING 12 INCHES");
            telemetry.update();

            if (!driveDistance(-12.0)) {
                reportFailure("12-inch reverse failed");
                return;
            }

            sleep(500);

            if (!opModeIsActive()) return;


            // STEP 4: SHOOT WHILE APRILTAG IS VISIBLE
            // Accumulate 20 seconds of actual visible-tag time.

            telemetry.addLine("WAITING FOR APRILTAG VISIBILITY");
            telemetry.update();

            if (!shootDuringAprilTagVisibility()) {
                reportFailure("AprilTag shooting sequence interrupted");
                return;
            }

            sleep(250);

            if (!opModeIsActive()) return;


            // STEP 5: FORWARD 120 INCHES

            telemetry.addLine("DRIVING FORWARD 120 INCHES");
            telemetry.update();

            if (!driveDistance(120.0)) {
                reportFailure("120-inch drive failed");
                return;
            }

            sleep(250);

            if (!opModeIsActive()) return;


            // STEP 6: TURN LEFT 90 DEGREES

            telemetry.addLine("TURNING LEFT 90 DEGREES");
            telemetry.update();

            if (!turnLeft(90.0)) {
                reportFailure("Second 90-degree turn failed");
                return;
            }

            sleep(250);

            if (!opModeIsActive()) return;


            // STEP 7: FORWARD 48 INCHES

            telemetry.addLine("DRIVING FORWARD 48 INCHES");
            telemetry.update();

            if (!driveDistance(48.0)) {
                reportFailure("48-inch drive failed");
                return;
            }

            stopAll();

            telemetry.addLine("OA COMPLETE");
            telemetry.update();

        } finally {
            stopAll();
            limelight.stop();
        }
    }


    // =========================================================
    // HARDWARE INITIALIZATION
    // =========================================================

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

        pollenTransition = hardwareMap.get(
                CRServo.class, "pollen_transition");

        nectarTransition = hardwareMap.get(
                CRServo.class, "nectar_transition");

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class, "pinpoint");

        limelight = hardwareMap.get(
                Limelight3A.class, "limelight");


        // DRIVE MOTOR DIRECTIONS

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);

        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        setDriveZeroPowerBehavior();

        setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);


        // SHOOTER

        pollenShooter.setPower(0);

        pollenShooter.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);


        // TRANSITION SERVOS

        pollenTransition.setPower(0);
        nectarTransition.setPower(0);


        // PINPOINT CONFIGURATION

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


        // LIMELIGHT CONFIGURATION

        limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
        limelight.start();

        stopAll();
    }


    // =========================================================
    // SHOOTING AND APRILTAG VISIBILITY
    // =========================================================

    private boolean shootDuringAprilTagVisibility() {

        long accumulatedVisibleTime = 0;
        long previousLoopTime = System.currentTimeMillis();

        while (opModeIsActive()
                && accumulatedVisibleTime < REQUIRED_VISIBLE_TIME_MS) {

            long currentTime = System.currentTimeMillis();

            long deltaTime = currentTime - previousLoopTime;

            previousLoopTime = currentTime;

            boolean tagVisible = hasAprilTag();

            if (tagVisible) {

                accumulatedVisibleTime += deltaTime;

                // RUN SHOOTER

                pollenShooter.setPower(SHOOTER_POWER);

                // RUN BOTH CONTINUOUS ROTATION SERVOS

                runTransitions();

            } else {

                // NO VALID APRILTAG:
                // STOP SHOOTER AND TRANSITIONS.
                // Invisible periods do not count toward 20 seconds.

                stopShootingMechanisms();
            }

            telemetry.addData(
                    "AprilTag visible", tagVisible);

            telemetry.addData(
                    "Visible time",
                    "%.2f / 20.00 seconds",
                    accumulatedVisibleTime / 1000.0);

            telemetry.addData(
                    "Shooter power", "50 percent");

            telemetry.update();

            idle();
        }

        stopShootingMechanisms();

        return opModeIsActive()
                && accumulatedVisibleTime >= REQUIRED_VISIBLE_TIME_MS;
    }


    // =========================================================
    // APRILTAG DETECTION
    // =========================================================

    private boolean hasAprilTag() {

        LLResult result = limelight.getLatestResult();

        if (result == null) {
            return false;
        }

        if (!result.isValid()) {
            return false;
        }

        // Reject stale camera results.

        if (limelight.getTimeSinceLastUpdate() > MAX_RESULT_AGE_MS) {
            return false;
        }

        List<LLResultTypes.FiducialResult> fiducials =
                result.getFiducialResults();

        return fiducials != null && !fiducials.isEmpty();
    }


    // =========================================================
    // TRANSITION SERVO CONTROL
    // =========================================================

    private void runTransitions() {

        pollenTransition.setPower(
                POLLEN_TRANSITION_POWER);

        nectarTransition.setPower(
                NECTAR_TRANSITION_POWER);
    }


    private void stopTransitions() {

        pollenTransition.setPower(0.0);
        nectarTransition.setPower(0.0);
    }


    // =========================================================
    // SHOOTER CONTROL
    // =========================================================

    private void stopShootingMechanisms() {

        pollenShooter.setPower(0);

        stopTransitions();
    }


    // =========================================================
    // ENCODER-BASED DRIVE
    // Positive inches = forward
    // Negative inches = reverse
    // =========================================================

    private boolean driveDistance(double inches) {

        if (inches == 0) {
            stopDrive();
            return true;
        }

        DcMotor[] motors = getDriveMotors();

        int targetTicks = (int) Math.round(
                inches * TICKS_PER_INCH);

        int[] targetPositions = new int[4];
        int[] lastPositions = new int[4];
        long[] lastProgressTimes = new long[4];

        long startTime = System.currentTimeMillis();

        double timeoutSeconds =
                DRIVE_TIMEOUT_BASE
                        + Math.abs(inches) * DRIVE_TIMEOUT_PER_INCH;


        // SET TARGET POSITIONS

        for (int i = 0; i < motors.length; i++) {

            int current = motors[i].getCurrentPosition();

            targetPositions[i] = current + targetTicks;

            lastPositions[i] = current;

            lastProgressTimes[i] = startTime;

            motors[i].setTargetPosition(
                    targetPositions[i]);

            motors[i].setMode(
                    DcMotor.RunMode.RUN_TO_POSITION);
        }


        // APPLY POWER

        for (DcMotor motor : motors) {
            motor.setPower(DRIVE_POWER);
        }

        boolean successful = false;

        while (opModeIsActive() && anyMotorBusy(motors)) {

            long now = System.currentTimeMillis();

            double elapsed =
                    (now - startTime) / 1000.0;


            // TIMEOUT CHECK

            if (elapsed >= timeoutSeconds) {

                telemetry.addLine("DRIVE TIMEOUT - STOPPING");
                telemetry.update();

                break;
            }


            // STALL CHECK

            boolean stalled = false;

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


            // TELEMETRY

            telemetry.addData(
                    "Drive distance", "%.1f inches", inches);

            telemetry.addData(
                    "Target ticks", targetTicks);

            telemetry.addData(
                    "FL position", motors[0].getCurrentPosition());

            telemetry.addData(
                    "FR position", motors[1].getCurrentPosition());

            telemetry.addData(
                    "BL position", motors[2].getCurrentPosition());

            telemetry.addData(
                    "BR position", motors[3].getCurrentPosition());

            telemetry.addData(
                    "Elapsed", "%.2f / %.2f seconds",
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


    // =========================================================
    // PINPOINT-BASED LEFT TURN
    // =========================================================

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


            telemetry.addData(
                    "Target heading", "%.2f", targetHeading);

            telemetry.addData(
                    "Current heading", "%.2f", currentHeading);

            telemetry.addData(
                    "Turn error", "%.2f", error);

            telemetry.update();

            idle();
        }

        stopDrive();

        return false;
    }


    // =========================================================
    // DRIVE HELPERS
    // =========================================================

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
            double fl,
            double fr,
            double bl,
            double br) {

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


    private double clip(
            double value,
            double min,
            double max) {

        return Math.max(min, Math.min(max, value));
    }


    // =========================================================
    // STOP AND FAILURE HANDLING
    // =========================================================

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
