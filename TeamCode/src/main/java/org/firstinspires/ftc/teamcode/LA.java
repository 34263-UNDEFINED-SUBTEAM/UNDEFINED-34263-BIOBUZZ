
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Autonomous(name = "LA", group = "Autonomous")
public class LA extends LinearOpMode {

    // =========================================
    // HARDWARE
    // =========================================

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    private DcMotor pollenShooter;
    private CRServo pollenTransition;

    private GoBildaPinpointDriver pinpoint;

    // =========================================
    // DIAGNOSTIC DATA
    // =========================================

    private String lastDriveStopReason = "NOT STARTED";
    private String lastTurnStopReason = "NOT ATTEMPTED";

    private double lastDrivePinpointInches = 0.0;
    private double lastDriveEncoderInches = 0.0;
    private double lastDriveTargetInches = 0.0;

    private double lastDriveStartX = 0.0;
    private double lastDriveEndX = 0.0;

    private double lastTurnStartHeading = 0.0;
    private double lastTurnEndHeading = 0.0;
    private double lastTurnError = 0.0;

    // =========================================
    // DRIVE CALIBRATION
    // =========================================

    private static final double TICKS_PER_INCH = 41.81;

    private static final double DRIVE_POWER = 0.18;
    private static final double DRIVE_TOLERANCE = 0.5;
    private static final double DRIVE_TIMEOUT_SECONDS = 25.0;

    // =========================================
    // PINPOINT SETTINGS
    // =========================================

    private static final double X_OFFSET_MM = 0.0;
    private static final double Y_OFFSET_MM = 0.0;

    private static final double TURN_KP = 0.008;
    private static final double TURN_MIN_POWER = 0.08;
    private static final double TURN_MAX_POWER = 0.18;
    private static final double TURN_TOLERANCE = 2.0;
    private static final double TURN_TIMEOUT = 8.0;

    // =========================================
    // SHOOTER SETTINGS
    // =========================================

    private static final double SHOOTER_POWER = 0.75;

    // Reversed from the previous version.
    private static final double TRANSITION_POWER = -1.0;

    private static final long SHOOTER_TIME_MS = 10000;

    // =========================================
    // MAIN AUTONOMOUS
    // =========================================

    @Override
    public void runOpMode() {

        initializeHardware();

        telemetry.addLine("LA READY");
        telemetry.addLine("Pinpoint initialized");
        telemetry.addLine("Shooter sequence: 10 seconds");
        telemetry.addLine("Transition: REVERSED");
        telemetry.addLine("Drive: 126 inches");
        telemetry.addLine("Turn: 90 degrees left");
        telemetry.addLine("Final drive: 24 inches");
        telemetry.addLine("Waiting for start");
        telemetry.update();

        waitForStart();

        if (!opModeIsActive()) {
            stopAll();
            return;
        }

        try {

            // =================================
            // STEP 1: SHOOT FOR 10 SECONDS
            // =================================

            telemetry.addLine("RUNNING SHOOTER AND TRANSITION");
            telemetry.update();

            runShooterSequence();

            if (!opModeIsActive()) return;

            sleep(300);

            // =================================
            // STEP 2: DRIVE FORWARD 10.5 FEET
            // =================================

            telemetry.addLine("DRIVING FORWARD 10.5 FEET");
            telemetry.update();

            if (!driveForward(126.0)) {
                reportFailure("126-inch drive failed or safety limit reached");
                return;
            }

            if (!opModeIsActive()) return;

            sleep(300);

            // =================================
            // STEP 3: TURN LEFT 90 DEGREES
            // =================================

            telemetry.addLine("TURNING LEFT 90 DEGREES");
            telemetry.update();

            if (!turnLeft(90.0)) {
                reportFailure("90-degree turn failed");
                return;
            }

            if (!opModeIsActive()) return;

            sleep(300);

            // =================================
            // STEP 4: DRIVE FORWARD 2 FEET
            // =================================

            telemetry.addLine("DRIVING FORWARD 24 INCHES");
            telemetry.update();

            if (!driveForward(24.0)) {
                reportFailure("24-inch drive failed or safety limit reached");
                return;
            }

            // =================================
            // STEP 5: COMPLETE
            // =================================

            stopAll();

            telemetry.addLine("LA AUTONOMOUS COMPLETE");
            telemetry.addLine("All mechanisms stopped");
            telemetry.update();

        } finally {
            stopAll();
        }
    }

    // =========================================
    // HARDWARE INITIALIZATION
    // =========================================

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

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class, "pinpoint");

        // Drive motor directions
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);

        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        setDriveZeroPowerBehavior();

        setDriveMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Shooter initialization
        pollenShooter.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        pollenShooter.setPower(0);
        pollenTransition.setPower(0);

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

        for (int i = 0; i < 25; i++) {
            pinpoint.update();
            sleep(20);
        }

        stopAll();
    }

    // =========================================
    // SHOOTER SEQUENCE
    // =========================================

    private void runShooterSequence() {

        long startTime = System.currentTimeMillis();

        pollenShooter.setPower(SHOOTER_POWER);
        pollenTransition.setPower(TRANSITION_POWER);

        while (opModeIsActive()
                && System.currentTimeMillis() - startTime
                < SHOOTER_TIME_MS) {

            double elapsed =
                    (System.currentTimeMillis() - startTime) / 1000.0;

            telemetry.addLine("SHOOTER RUNNING");
            telemetry.addData("Shooter power", "75 percent");
            telemetry.addData("Transition power", "-100 percent (reversed)");
            telemetry.addData("Elapsed", "%.1f / 10 seconds", elapsed);
            telemetry.update();

            idle();
        }

        stopShooting();

        telemetry.addLine("SHOOTER SEQUENCE COMPLETE");
        telemetry.update();
    }

    private void stopShooting() {

        pollenShooter.setPower(0);
        pollenTransition.setPower(0);
    }

    // =========================================
    // PINPOINT FORWARD DRIVE
    // WITH ENCODER SAFETY LIMIT
    // =========================================

    private boolean driveForward(double targetInches) {

        pinpoint.update();

        double startX = pinpoint.getPosX(DistanceUnit.INCH);
        int[] startTicks = getEncoderPositions();

        long startTime = System.currentTimeMillis();

        int settledLoops = 0;
        boolean reachedTarget = false;

        String stopReason = "OPMODE STOPPED OR DRIVE INTERRUPTED";

        double traveledByPinpoint = 0.0;
        double traveledByEncoders = 0.0;
        double currentX = startX;

        double maximumAllowedDistance = targetInches + 1.0;

        lastDriveTargetInches = targetInches;
        lastDriveStartX = startX;
        lastDriveStopReason = "DRIVE RUNNING";

        while (opModeIsActive()) {

            pinpoint.update();

            currentX = pinpoint.getPosX(DistanceUnit.INCH);

            traveledByPinpoint = currentX - startX;

            traveledByEncoders =
                    getAverageEncoderTravel(startTicks);

            double remaining =
                    targetInches - traveledByPinpoint;

            double elapsed =
                    (System.currentTimeMillis() - startTime) / 1000.0;

            // Encoder safety limit
            if (traveledByEncoders >= maximumAllowedDistance) {
                stopReason = "ENCODER SAFETY LIMIT REACHED";
                break;
            }

            // Pinpoint safety limit
            if (traveledByPinpoint >= maximumAllowedDistance) {
                stopReason = "PINPOINT SAFETY LIMIT REACHED";
                break;
            }

            // Target reached
            if (Math.abs(remaining) <= DRIVE_TOLERANCE) {

                settledLoops++;

                stopDrive();

                if (settledLoops >= 5) {
                    reachedTarget = true;
                    stopReason = "TARGET REACHED";
                    break;
                }

            } else {

                settledLoops = 0;

                double power = Math.min(
                        DRIVE_POWER,
                        Math.abs(remaining) * 0.035);

                power = Math.max(0.07, power);

                double heading =
                        pinpoint.getHeading(AngleUnit.DEGREES);

                double headingCorrection =
                        clip(-heading * 0.006, -0.06, 0.06);

                setDrivePower(
                        power - headingCorrection,
                        power + headingCorrection,
                        power - headingCorrection,
                        power + headingCorrection
                );
            }

            // Timeout
            if (elapsed >= DRIVE_TIMEOUT_SECONDS) {
                stopReason = "DRIVE TIMEOUT";
                break;
            }

            // LIVE DIAGNOSTICS
            telemetry.addLine("DRIVE DIAGNOSTICS - LIVE");

            telemetry.addData(
                    "Target (in)", "%.2f", targetInches);

            telemetry.addData(
                    "Pinpoint start X", "%.2f", startX);

            telemetry.addData(
                    "Pinpoint current X", "%.2f", currentX);

            telemetry.addData(
                    "Pinpoint delta (in)", "%.2f", traveledByPinpoint);

            telemetry.addData(
                    "Encoder travel (in)", "%.2f", traveledByEncoders);

            telemetry.addData(
                    "Remaining (in)", "%.2f", remaining);

            telemetry.addData(
                    "Heading (deg)", "%.2f",
                    pinpoint.getHeading(AngleUnit.DEGREES));

            telemetry.addData(
                    "Elapsed (sec)", "%.1f", elapsed);

            telemetry.addData("Stop condition", "monitoring");

            telemetry.update();

            idle();
        }

        stopDrive();

        pinpoint.update();

        lastDriveEndX = pinpoint.getPosX(DistanceUnit.INCH);

        lastDrivePinpointInches = lastDriveEndX - startX;

        lastDriveEncoderInches =
                getAverageEncoderTravel(startTicks);

        lastDriveStopReason = stopReason;

        telemetry.addLine("DRIVE STEP FINISHED");

        telemetry.addData(
                "Drive stop reason", lastDriveStopReason);

        telemetry.addData(
                "Requested distance (in)", "%.2f", targetInches);

        telemetry.addData(
                "Pinpoint start X", "%.2f", lastDriveStartX);

        telemetry.addData(
                "Pinpoint end X", "%.2f", lastDriveEndX);

        telemetry.addData(
                "Pinpoint measured (in)", "%.2f",
                lastDrivePinpointInches);

        telemetry.addData(
                "Encoder measured (in)", "%.2f",
                lastDriveEncoderInches);

        telemetry.update();

        return reachedTarget && opModeIsActive();
    }

    // =========================================
    // DRIVE ENCODER DIAGNOSTICS
    // =========================================

    private int[] getEncoderPositions() {

        return new int[] {
                frontLeft.getCurrentPosition(),
                frontRight.getCurrentPosition(),
                backLeft.getCurrentPosition(),
                backRight.getCurrentPosition()
        };
    }

    private double getAverageEncoderTravel(int[] startingTicks) {

        int[] currentTicks = getEncoderPositions();

        double total = 0;

        for (int i = 0; i < 4; i++) {

            total += Math.abs(
                    currentTicks[i] - startingTicks[i]);
        }

        double averageTicks = total / 4.0;

        return averageTicks / TICKS_PER_INCH;
    }

    // =========================================
    // PINPOINT LEFT TURN
    // =========================================

    private boolean turnLeft(double degrees) {

        pinpoint.update();

        double startHeading =
                pinpoint.getHeading(AngleUnit.DEGREES);

        double targetHeading = startHeading + degrees;

        long startTime = System.currentTimeMillis();

        int settledLoops = 0;

        String stopReason = "OPMODE STOPPED OR TURN INTERRUPTED";

        double currentHeading = startHeading;
        double error = degrees;

        lastTurnStartHeading = startHeading;
        lastTurnStopReason = "TURN RUNNING";

        while (opModeIsActive()) {

            pinpoint.update();

            currentHeading =
                    pinpoint.getHeading(AngleUnit.DEGREES);

            error =
                    normalizeDegrees(targetHeading - currentHeading);

            if (Math.abs(error) <= TURN_TOLERANCE) {

                settledLoops++;

                stopDrive();

                if (settledLoops >= 5) {

                    stopReason = "TURN TARGET REACHED";

                    lastTurnEndHeading = currentHeading;
                    lastTurnError = error;
                    lastTurnStopReason = stopReason;

                    return true;
                }

            } else {

                settledLoops = 0;

                double turnPower = clip(
                        Math.abs(error) * TURN_KP,
                        TURN_MIN_POWER,
                        TURN_MAX_POWER);

                turnPower *= Math.signum(error);

                setDrivePower(
                        -turnPower,
                        turnPower,
                        -turnPower,
                        turnPower);
            }

            double elapsed =
                    (System.currentTimeMillis() - startTime) / 1000.0;

            if (elapsed >= TURN_TIMEOUT) {
                stopReason = "TURN TIMEOUT";
                break;
            }

            // LIVE TURN DIAGNOSTICS
            telemetry.addLine("TURN DIAGNOSTICS - LIVE");

            telemetry.addData(
                    "Start heading", "%.2f", startHeading);

            telemetry.addData(
                    "Target heading", "%.2f", targetHeading);

            telemetry.addData(
                    "Current heading", "%.2f", currentHeading);

            telemetry.addData(
                    "Turn error", "%.2f", error);

            telemetry.addData(
                    "Elapsed (sec)", "%.1f", elapsed);

            telemetry.update();

            idle();
        }

        stopDrive();

        pinpoint.update();

        lastTurnEndHeading =
                pinpoint.getHeading(AngleUnit.DEGREES);

        lastTurnError =
                normalizeDegrees(targetHeading - lastTurnEndHeading);

        lastTurnStopReason = stopReason;

        return false;
    }

    // =========================================
    // DRIVE HELPERS
    // =========================================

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
    }

    private double normalizeDegrees(double angle) {

        while (angle > 180) {
            angle -= 360;
        }

        while (angle < -180) {
            angle += 360;
        }

        return angle;
    }

    private double clip(double value, double min, double max) {

        return Math.max(min, Math.min(max, value));
    }

    // =========================================
    // FAILURE HANDLING
    // =========================================

    private void reportFailure(String message) {

        stopAll();

        // Keep diagnostics visible until STOP is pressed.
        while (opModeIsActive()) {

            telemetry.addLine(
                    "LA AUTONOMOUS STOPPED - DIAGNOSTICS");

            telemetry.addData("Failure", message);

            telemetry.addData(
                    "Last drive stop reason", lastDriveStopReason);

            telemetry.addData(
                    "Drive requested (in)", "%.2f",
                    lastDriveTargetInches);

            telemetry.addData(
                    "Pinpoint start X", "%.2f",
                    lastDriveStartX);

            telemetry.addData(
                    "Pinpoint end X", "%.2f",
                    lastDriveEndX);

            telemetry.addData(
                    "Pinpoint measured (in)", "%.2f",
                    lastDrivePinpointInches);

            telemetry.addData(
                    "Encoder measured (in)", "%.2f",
                    lastDriveEncoderInches);

            telemetry.addData(
                    "Last turn status", lastTurnStopReason);

            telemetry.addData(
                    "Turn start heading", "%.2f",
                    lastTurnStartHeading);

            telemetry.addData(
                    "Turn end heading", "%.2f",
                    lastTurnEndHeading);

            telemetry.addData(
                    "Turn error", "%.2f",
                    lastTurnError);

            telemetry.addLine(
                    "Motors stopped. Press STOP to return to INIT.");

            telemetry.update();

            idle();
        }

        stopAll();
    }
}
