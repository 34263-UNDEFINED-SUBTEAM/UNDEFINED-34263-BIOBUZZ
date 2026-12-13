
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
    // ENCODER DRIVE SETTINGS
    // =========================================

    private static final double TICKS_PER_INCH = 37.0;

    private static final double DRIVE_POWER = 0.75;
    private static final double DRIVE_TOLERANCE_INCHES = 0.5;
    private static final double ENCODER_OVERRUN_MARGIN_INCHES = 1.5;

    private static final double DRIVE_TIMEOUT_SECONDS = 30.0;

    private static final double DRIVE_KP = 0.035;
    private static final double DRIVE_MIN_POWER = 0.12;

    // Heading correction while driving
    private static final double HEADING_KP = 0.006;
    private static final double MAX_HEADING_CORRECTION = 0.06;

    // =========================================
    // PINPOINT SETTINGS
    // =========================================

    private static final double X_OFFSET_MM = 0.0;
    private static final double Y_OFFSET_MM = 0.0;

    // =========================================
    // TURN SETTINGS
    // =========================================

    private static final double TURN_KP = 0.008;
    private static final double TURN_MIN_POWER = 0.08;
    private static final double TURN_MAX_POWER = 0.18;
    private static final double TURN_TOLERANCE = 2.0;
    private static final double TURN_TIMEOUT_SECONDS = 8.0;

    // =========================================
    // SHOOTER SETTINGS
    // =========================================

    private static final double SHOOTER_POWER = 0.50;
    private static final double TRANSITION_POWER = -1.0;

    private static final long SHOOTER_TIME_MS = 15000;
    private static final long TRANSITION_DELAY_MS = 8000;

    // =========================================
    // AUTONOMOUS DISTANCES
    // =========================================

    private static final double FIRST_DRIVE_INCHES = 117.6;
    private static final double FINAL_DRIVE_INCHES = 72.0;
    private static final double TURN_LEFT_DEGREES = 90.0;

    // =========================================
    // DIAGNOSTICS
    // =========================================

    private String lastDriveStopReason = "NOT STARTED";
    private String lastTurnStopReason = "NOT STARTED";

    private double lastDriveTarget = 0.0;
    private double lastDriveDistance = 0.0;

    private double lastTurnStart = 0.0;
    private double lastTurnEnd = 0.0;
    private double lastTurnError = 0.0;

    // =========================================
    // MAIN AUTONOMOUS
    // =========================================

    @Override
    public void runOpMode() {

        initializeHardware();

        telemetry.addLine("LA READY");
        telemetry.addLine("Shooter: 50% for 15 seconds");
        telemetry.addLine("Transition: starts after 8 seconds");
        telemetry.addLine("First drive: 9.8 feet");
        telemetry.addLine("Turn: 90 degrees left");
        telemetry.addLine("Final drive: 6 feet");
        telemetry.addLine("Encoder conversion: 37 ticks/inch");
        telemetry.addLine("Maximum drive power: 75%");
        telemetry.update();

        waitForStart();

        if (!opModeIsActive()) {
            stopAll();
            return;
        }

        try {

            // STEP 1: SHOOTERS

            telemetry.addLine("STEP 1: SHOOTERS");
            telemetry.update();

            runShooterSequence();

            if (!opModeIsActive()) return;

            sleep(300);

            // STEP 2: DRIVE 9.8 FEET

            telemetry.addLine("STEP 2: FIRST DRIVE");
            telemetry.update();

            if (!driveForward(FIRST_DRIVE_INCHES)) {
                reportFailure("FIRST DRIVE FAILED");
                return;
            }

            if (!opModeIsActive()) return;

            sleep(300);

            // STEP 3: TURN LEFT 90 DEGREES

            telemetry.addLine("STEP 3: TURN LEFT");
            telemetry.update();

            if (!turnLeft(TURN_LEFT_DEGREES)) {
                reportFailure("90 DEGREE TURN FAILED");
                return;
            }

            if (!opModeIsActive()) return;

            sleep(300);

            // STEP 4: FINAL PARKING DRIVE

            telemetry.addLine("STEP 4: PARKING DRIVE");
            telemetry.update();

            if (!driveForward(FINAL_DRIVE_INCHES)) {
                reportFailure("FINAL PARKING DRIVE FAILED");
                return;
            }

            if (!opModeIsActive()) return;

            // STEP 5: COMPLETE

            stopAll();

            telemetry.addLine("AUTONOMOUS COMPLETE");
            telemetry.addLine("PARKING FINISHED");
            telemetry.update();

        } finally {
            stopAll();
        }
    }

    // =========================================
    // INITIALIZE HARDWARE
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

        // Motor directions

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);

        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        // Drive motor braking

        setDriveZeroPowerBehavior();

        // Reset drive encoders

        setDriveMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Shooter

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

        boolean transitionStarted = false;

        pollenShooter.setPower(SHOOTER_POWER);
        pollenTransition.setPower(0);

        while (opModeIsActive()
                && System.currentTimeMillis() - startTime
                < SHOOTER_TIME_MS) {

            long elapsed =
                    System.currentTimeMillis() - startTime;

            if (!transitionStarted
                    && elapsed >= TRANSITION_DELAY_MS) {

                pollenTransition.setPower(TRANSITION_POWER);
                transitionStarted = true;
            }

            telemetry.addLine("SHOOTER SEQUENCE");

            telemetry.addData(
                    "Shooter power", "50 percent");

            telemetry.addData(
                    "Elapsed", "%.1f / 15 seconds",
                    elapsed / 1000.0);

            telemetry.addData(
                    "Transition",
                    transitionStarted ? "RUNNING" : "WAITING");

            telemetry.update();

            idle();
        }

        stopShooting();

        telemetry.addLine("SHOOTERS STOPPED");
        telemetry.update();
    }

    private void stopShooting() {
        pollenShooter.setPower(0);
        pollenTransition.setPower(0);
    }

    // =========================================
    // ENCODER DISTANCE CALCULATION
    // =========================================

    private double getAverageEncoderTravel(
            int startFL,
            int startFR,
            int startBL,
            int startBR) {

        double fl = Math.abs(
                frontLeft.getCurrentPosition() - startFL);

        double fr = Math.abs(
                frontRight.getCurrentPosition() - startFR);

        double bl = Math.abs(
                backLeft.getCurrentPosition() - startBL);

        double br = Math.abs(
                backRight.getCurrentPosition() - startBR);

        return (fl + fr + bl + br) / 4.0;
    }

    // =========================================
    // ENCODER-BASED FORWARD DRIVE
    // =========================================

    private boolean driveForward(double targetInches) {

        // Record starting encoder positions

        int startFL = frontLeft.getCurrentPosition();
        int startFR = frontRight.getCurrentPosition();
        int startBL = backLeft.getCurrentPosition();
        int startBR = backRight.getCurrentPosition();

        // Record starting heading for heading correction

        pinpoint.update();

        double startHeading =
                pinpoint.getHeading(AngleUnit.DEGREES);

        double targetTicks =
                targetInches * TICKS_PER_INCH;

        double toleranceTicks =
                DRIVE_TOLERANCE_INCHES * TICKS_PER_INCH;

        double overrunTicks =
                (targetInches + ENCODER_OVERRUN_MARGIN_INCHES)
                        * TICKS_PER_INCH;

        long startTime = System.currentTimeMillis();

        int settledLoops = 0;

        boolean reachedTarget = false;

        String stopReason = "INTERRUPTED";

        double traveledTicks = 0.0;
        double traveledInches = 0.0;

        lastDriveTarget = targetInches;
        lastDriveStopReason = "RUNNING";

        while (opModeIsActive()) {

            // Read encoder travel

            traveledTicks = getAverageEncoderTravel(
                    startFL,
                    startFR,
                    startBL,
                    startBR
            );

            traveledInches =
                    traveledTicks / TICKS_PER_INCH;

            double remainingTicks =
                    targetTicks - traveledTicks;

            double remainingInches =
                    remainingTicks / TICKS_PER_INCH;

            double elapsed =
                    (System.currentTimeMillis() - startTime) / 1000.0;

            // Check for excessive overrun

            if (traveledTicks >= overrunTicks) {

                stopReason = "ENCODER OVERRUN";
                break;
            }

            // Check whether target has been reached

            if (remainingTicks <= toleranceTicks) {

                stopDrive();

                settledLoops++;

                if (settledLoops >= 3) {

                    reachedTarget = true;
                    stopReason = "ENCODER TARGET REACHED";
                    break;
                }

            } else {

                settledLoops = 0;

                // Calculate drive power

                double power = Math.min(
                        DRIVE_POWER,
                        remainingInches * DRIVE_KP
                );

                power = Math.max(
                        DRIVE_MIN_POWER,
                        power
                );

                // Correct heading relative to the start
                // of THIS drive, not the original field heading.

                pinpoint.update();

                double currentHeading =
                        pinpoint.getHeading(AngleUnit.DEGREES);

                double headingError =
                        normalizeDegrees(currentHeading - startHeading);

                double correction = clip(
                        headingError * HEADING_KP,
                        -MAX_HEADING_CORRECTION,
                        MAX_HEADING_CORRECTION
                );

                // Apply motor power

                setDrivePower(
                        power + correction,
                        power - correction,
                        power + correction,
                        power - correction
                );
            }

            // Timeout protection

            if (elapsed >= DRIVE_TIMEOUT_SECONDS) {

                stopReason = "DRIVE TIMEOUT";
                break;
            }

            // Telemetry

            telemetry.addLine("ENCODER DRIVE");

            telemetry.addData(
                    "Target", "%.2f inches", targetInches);

            telemetry.addData(
                    "Travel", "%.2f inches", traveledInches);

            telemetry.addData(
                    "Remaining", "%.2f inches", remainingInches);

            telemetry.addData(
                    "Encoder ticks", "%.0f / %.0f",
                    traveledTicks, targetTicks);

            telemetry.addData(
                    "Ticks per inch", "%.1f", TICKS_PER_INCH);

            telemetry.addData(
                    "Heading error", "%.2f degrees",
                    normalizeDegrees(
                            pinpoint.getHeading(AngleUnit.DEGREES)
                                    - startHeading));

            telemetry.addData(
                    "Drive power ceiling", "75 percent");

            telemetry.addData(
                    "Elapsed", "%.1f seconds", elapsed);

            telemetry.addData(
                    "Status", stopReason);

            telemetry.update();

            idle();
        }

        stopDrive();

        // Final encoder reading

        traveledTicks = getAverageEncoderTravel(
                startFL,
                startFR,
                startBL,
                startBR
        );

        traveledInches =
                traveledTicks / TICKS_PER_INCH;

        lastDriveDistance = traveledInches;
        lastDriveStopReason = stopReason;

        telemetry.addLine("DRIVE FINISHED");

        telemetry.addData(
                "Stop reason", stopReason);

        telemetry.addData(
                "Requested distance", "%.2f inches", targetInches);

        telemetry.addData(
                "Measured distance", "%.2f inches", traveledInches);

        telemetry.addData(
                "Encoder ticks", "%.0f", traveledTicks);

        telemetry.update();

        return reachedTarget && opModeIsActive();
    }

    // =========================================
    // TURN LEFT
    // =========================================

    private boolean turnLeft(double degrees) {

        pinpoint.update();

        double startHeading =
                pinpoint.getHeading(AngleUnit.DEGREES);

        double targetHeading =
                normalizeDegrees(startHeading + degrees);

        long startTime = System.currentTimeMillis();

        int settledLoops = 0;

        double currentHeading = startHeading;
        double error = degrees;

        lastTurnStart = startHeading;
        lastTurnStopReason = "RUNNING";

        while (opModeIsActive()) {

            pinpoint.update();

            currentHeading =
                    pinpoint.getHeading(AngleUnit.DEGREES);

            error = normalizeDegrees(
                    targetHeading - currentHeading);

            if (Math.abs(error) <= TURN_TOLERANCE) {

                stopDrive();

                settledLoops++;

                if (settledLoops >= 5) {

                    lastTurnEnd = currentHeading;
                    lastTurnError = error;
                    lastTurnStopReason = "TURN COMPLETE";

                    return true;
                }

            } else {

                settledLoops = 0;

                double power = clip(
                        Math.abs(error) * TURN_KP,
                        TURN_MIN_POWER,
                        TURN_MAX_POWER
                );

                power *= Math.signum(error);

                setDrivePower(
                        -power,
                        power,
                        -power,
                        power
                );
            }

            double elapsed =
                    (System.currentTimeMillis() - startTime) / 1000.0;

            if (elapsed >= TURN_TIMEOUT_SECONDS) {

                lastTurnStopReason = "TURN TIMEOUT";
                break;
            }

            telemetry.addLine("TURNING LEFT");

            telemetry.addData(
                    "Start heading", "%.2f", startHeading);

            telemetry.addData(
                    "Target heading", "%.2f", targetHeading);

            telemetry.addData(
                    "Current heading", "%.2f", currentHeading);

            telemetry.addData(
                    "Turn error", "%.2f", error);

            telemetry.addData(
                    "Elapsed", "%.1f seconds", elapsed);

            telemetry.update();

            idle();
        }

        stopDrive();

        pinpoint.update();

        lastTurnEnd =
                pinpoint.getHeading(AngleUnit.DEGREES);

        lastTurnError = normalizeDegrees(
                targetHeading - lastTurnEnd);

        return false;
    }

    // =========================================
    // MOTOR POWER HELPERS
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

    private void stopDrive() {

        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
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

    private void stopAll() {

        stopDrive();

        if (pollenShooter != null) {
            pollenShooter.setPower(0);
        }

        if (pollenTransition != null) {
            pollenTransition.setPower(0);
        }
    }

    // =========================================
    // MATH HELPERS
    // =========================================

    private double normalizeDegrees(double angle) {

        while (angle > 180) {
            angle -= 360;
        }

        while (angle < -180) {
            angle += 360;
        }

        return angle;
    }

    private double clip(
            double value,
            double min,
            double max) {

        return Math.max(min, Math.min(max, value));
    }

    // =========================================
    // FAILURE REPORTING
    // =========================================

    private void reportFailure(String message) {

        stopAll();

        while (opModeIsActive()) {

            telemetry.addLine("AUTONOMOUS STOPPED");

            telemetry.addData("Failure", message);

            telemetry.addData(
                    "Drive status", lastDriveStopReason);

            telemetry.addData(
                    "Drive target", "%.2f inches", lastDriveTarget);

            telemetry.addData(
                    "Drive measured", "%.2f inches", lastDriveDistance);

            telemetry.addData(
                    "Turn status", lastTurnStopReason);

            telemetry.addData(
                    "Turn start", "%.2f", lastTurnStart);

            telemetry.addData(
                    "Turn end", "%.2f", lastTurnEnd);

            telemetry.addData(
                    "Turn error", "%.2f", lastTurnError);

            telemetry.addLine("All motors stopped.");

            telemetry.update();

            idle();
        }

        stopAll();
    }
}
