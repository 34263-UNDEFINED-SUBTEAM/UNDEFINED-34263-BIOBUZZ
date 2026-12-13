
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
    // DIAGNOSTICS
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
    // DRIVE SETTINGS
    // =========================================

    private static final double TICKS_PER_INCH = 37.0;
    private static final double ENCODER_SAFETY_TICKS_PER_INCH = 37.0;

    private static final double DRIVE_POWER = 0.75;

    // Pinpoint target acceptance tolerance
    private static final double DRIVE_TOLERANCE = 1.5;

    // Encoder safety allowance
    private static final double DRIVE_SAFETY_MARGIN = 1.2;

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

    private static final double SHOOTER_POWER = 0.49;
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
    // MAIN AUTONOMOUS
    // =========================================

    @Override
    public void runOpMode() {

        initializeHardware();

        telemetry.addLine("LA READY");
        telemetry.addLine("Shooter: 49% for 15 seconds");
        telemetry.addLine("Transition starts after 8 seconds");
        telemetry.addLine("First drive: 9.8 feet");
        telemetry.addLine("Turn: 90 degrees left");
        telemetry.addLine("Final drive: 6 feet");
        telemetry.addLine("Drive power limit: 75%");
        telemetry.addLine("Encoder conversion: 37.0");
        telemetry.update();

        waitForStart();

        if (!opModeIsActive()) {
            stopAll();
            return;
        }

        try {

            // STEP 1: SHOOTER SEQUENCE

            telemetry.addLine("STARTING SHOOTER SEQUENCE");
            telemetry.update();

            runShooterSequence();

            if (!opModeIsActive()) return;

            sleep(300);

            // STEP 2: DRIVE FORWARD 9.8 FEET

            telemetry.addLine("DRIVING FORWARD 9.8 FEET");
            telemetry.update();

            if (!driveForward(FIRST_DRIVE_INCHES)) {
                reportFailure("First 9.8-foot drive failed");
                return;
            }

            if (!opModeIsActive()) return;

            sleep(300);

            // STEP 3: TURN LEFT 90 DEGREES

            telemetry.addLine("TURNING LEFT 90 DEGREES");
            telemetry.update();

            if (!turnLeft(TURN_LEFT_DEGREES)) {
                reportFailure("90-degree turn failed");
                return;
            }

            if (!opModeIsActive()) return;

            sleep(300);

            // STEP 4: DRIVE FORWARD 6 FEET

            telemetry.addLine("DRIVING FORWARD 6 FEET");
            telemetry.update();

            if (!driveForward(FINAL_DRIVE_INCHES)) {
                reportFailure("Final 6-foot drive failed");
                return;
            }

            // STEP 5: COMPLETE

            stopAll();

            telemetry.addLine("LA AUTONOMOUS COMPLETE");
            telemetry.addLine("Parking sequence finished");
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

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);

        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        setDriveZeroPowerBehavior();

        setDriveMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);

        pollenShooter.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        pollenShooter.setPower(0);
        pollenTransition.setPower(0);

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
    // Total duration: 15 seconds
    // Transition begins at 8 seconds
    // =========================================

    private void runShooterSequence() {

        long startTime = System.currentTimeMillis();

        boolean transitionStarted = false;

        pollenShooter.setPower(SHOOTER_POWER);
        pollenTransition.setPower(0);

        while (opModeIsActive()
                && System.currentTimeMillis() - startTime
                < SHOOTER_TIME_MS) {

            long elapsedMs =
                    System.currentTimeMillis() - startTime;

            double elapsedSeconds = elapsedMs / 1000.0;

            if (!transitionStarted
                    && elapsedMs >= TRANSITION_DELAY_MS) {

                pollenTransition.setPower(TRANSITION_POWER);
                transitionStarted = true;
            }

            telemetry.addLine("SHOOTER SEQUENCE RUNNING");

            telemetry.addData(
                    "Shooter power", "49 percent");

            telemetry.addData(
                    "Elapsed",
                    "%.1f / 15 seconds",
                    elapsedSeconds);

            telemetry.addData(
                    "Transition",
                    transitionStarted ? "RUNNING" : "WAITING");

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
    // PINPOINT DRIVE
    // =========================================

    private boolean driveForward(double targetInches) {

        pinpoint.update();

        double startX =
                pinpoint.getPosX(DistanceUnit.INCH);

        int[] startTicks = getEncoderPositions();

        long startTime = System.currentTimeMillis();

        int settledLoops = 0;

        boolean reachedTarget = false;

        String stopReason = "DRIVE INTERRUPTED";

        double traveledByPinpoint = 0.0;
        double traveledByEncoders = 0.0;
        double currentX = startX;

        double maximumAllowedDistance =
                targetInches + DRIVE_SAFETY_MARGIN;

        lastDriveTargetInches = targetInches;
        lastDriveStartX = startX;
        lastDriveStopReason = "DRIVE RUNNING";

        while (opModeIsActive()) {

            pinpoint.update();

            currentX =
                    pinpoint.getPosX(DistanceUnit.INCH);

            traveledByPinpoint = currentX - startX;

            traveledByEncoders =
                    getAverageEncoderTravel(startTicks);

            double remaining =
                    targetInches - traveledByPinpoint;

            double elapsed =
                    (System.currentTimeMillis() - startTime) / 1000.0;

            // FIRST: ACCEPT PINPOINT TARGET COMPLETION

            if (Math.abs(remaining) <= DRIVE_TOLERANCE) {

                stopDrive();

                settledLoops++;

                if (settledLoops >= 5) {

                    reachedTarget = true;
                    stopReason = "PINPOINT TARGET REACHED";
                    break;
                }

            } else {

                settledLoops = 0;

                // SECOND: CHECK ENCODER SAFETY

                if (traveledByEncoders >= maximumAllowedDistance) {

                    stopDrive();

                    // Recheck Pinpoint after stopping.
                    // If it confirms the robot is close to its
                    // target, accept the drive as completed.

                    for (int i = 0; i < 5; i++) {
                        pinpoint.update();
                        sleep(20);
                    }

                    currentX =
                            pinpoint.getPosX(DistanceUnit.INCH);

                    traveledByPinpoint = currentX - startX;

                    remaining =
                            targetInches - traveledByPinpoint;

                    traveledByEncoders =
                            getAverageEncoderTravel(startTicks);

                    if (Math.abs(remaining) <= DRIVE_TOLERANCE) {

                        reachedTarget = true;
                        stopReason =
                                "TARGET CONFIRMED AFTER ENCODER STOP";

                    } else {

                        stopReason =
                                "ENCODER SAFETY LIMIT REACHED";
                    }

                    break;
                }

                // THIRD: PINPOINT OVERRUN SAFETY

                if (traveledByPinpoint >= maximumAllowedDistance) {

                    stopReason =
                            "PINPOINT SAFETY LIMIT REACHED";
                    break;
                }

                // FOURTH: DRIVE TOWARD TARGET

                double power = Math.min(
                        DRIVE_POWER,
                        Math.abs(remaining) * 0.035
                );

                power = Math.max(0.07, power);

                double heading =
                        pinpoint.getHeading(AngleUnit.DEGREES);

                double headingCorrection = clip(
                        -heading * 0.006,
                        -0.06,
                        0.06
                );

                setDrivePower(
                        power - headingCorrection,
                        power + headingCorrection,
                        power - headingCorrection,
                        power + headingCorrection
                );
            }

            if (elapsed >= DRIVE_TIMEOUT_SECONDS) {

                stopReason = "DRIVE TIMEOUT";
                break;
            }

            telemetry.addLine("DRIVE DIAGNOSTICS");

            telemetry.addData(
                    "Target (in)", "%.2f", targetInches);

            telemetry.addData(
                    "Pinpoint distance",
                    "%.2f", traveledByPinpoint);

            telemetry.addData(
                    "Encoder distance",
                    "%.2f", traveledByEncoders);

            telemetry.addData(
                    "Remaining",
                    "%.2f", remaining);

            telemetry.addData(
                    "Drive power limit", "75 percent");

            telemetry.addData(
                    "Heading",
                    "%.2f",
                    pinpoint.getHeading(AngleUnit.DEGREES));

            telemetry.addData(
                    "Elapsed", "%.1f seconds", elapsed);

            telemetry.addData(
                    "Status", stopReason);

            telemetry.update();

            idle();
        }

        stopDrive();

        pinpoint.update();

        lastDriveEndX =
                pinpoint.getPosX(DistanceUnit.INCH);

        lastDrivePinpointInches =
                lastDriveEndX - startX;

        lastDriveEncoderInches =
                getAverageEncoderTravel(startTicks);

        lastDriveStopReason = stopReason;

        telemetry.addLine("DRIVE STEP FINISHED");

        telemetry.addData(
                "Stop reason", lastDriveStopReason);

        telemetry.addData(
                "Requested distance",
                "%.2f inches", targetInches);

        telemetry.addData(
                "Pinpoint distance",
                "%.2f inches", lastDrivePinpointInches);

        telemetry.addData(
                "Encoder distance",
                "%.2f inches", lastDriveEncoderInches);

        telemetry.update();

        return reachedTarget && opModeIsActive();
    }

    // =========================================
    // ENCODER HELPERS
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

        double total = 0.0;

        for (int i = 0; i < 4; i++) {

            total += Math.abs(
                    currentTicks[i] - startingTicks[i]);
        }

        double averageTicks = total / 4.0;

        return averageTicks / ENCODER_SAFETY_TICKS_PER_INCH;
    }

    // =========================================
    // LEFT TURN
    // =========================================

    private boolean turnLeft(double degrees) {

        pinpoint.update();

        double startHeading =
                pinpoint.getHeading(AngleUnit.DEGREES);

        double targetHeading =
                startHeading + degrees;

        long startTime = System.currentTimeMillis();

        int settledLoops = 0;

        String stopReason = "TURN INTERRUPTED";

        double currentHeading = startHeading;
        double error = degrees;

        lastTurnStartHeading = startHeading;
        lastTurnStopReason = "TURN RUNNING";

        while (opModeIsActive()) {

            pinpoint.update();

            currentHeading =
                    pinpoint.getHeading(AngleUnit.DEGREES);

            error = normalizeDegrees(
                    targetHeading - currentHeading);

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
                        TURN_MAX_POWER
                );

                turnPower *= Math.signum(error);

                setDrivePower(
                        -turnPower,
                        turnPower,
                        -turnPower,
                        turnPower
                );
            }

            double elapsed =
                    (System.currentTimeMillis() - startTime) / 1000.0;

            if (elapsed >= TURN_TIMEOUT) {

                stopReason = "TURN TIMEOUT";
                break;
            }

            telemetry.addLine("TURN DIAGNOSTICS");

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

        lastTurnEndHeading =
                pinpoint.getHeading(AngleUnit.DEGREES);

        lastTurnError = normalizeDegrees(
                targetHeading - lastTurnEndHeading);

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
    // FAILURE HANDLING
    // =========================================

    private void reportFailure(String message) {

        stopAll();

        while (opModeIsActive()) {

            telemetry.addLine(
                    "LA AUTONOMOUS STOPPED - DIAGNOSTICS");

            telemetry.addData("Failure", message);

            telemetry.addData(
                    "Last drive stop reason",
                    lastDriveStopReason);

            telemetry.addData(
                    "Requested drive",
                    "%.2f inches", lastDriveTargetInches);

            telemetry.addData(
                    "Pinpoint measured",
                    "%.2f inches", lastDrivePinpointInches);

            telemetry.addData(
                    "Encoder measured",
                    "%.2f inches", lastDriveEncoderInches);

            telemetry.addData(
                    "Last turn status",
                    lastTurnStopReason);

            telemetry.addData(
                    "Turn start heading",
                    "%.2f", lastTurnStartHeading);

            telemetry.addData(
                    "Turn end heading",
                    "%.2f", lastTurnEndHeading);

            telemetry.addData(
                    "Turn error",
                    "%.2f", lastTurnError);

            telemetry.addLine(
                    "Motors stopped. Press STOP to return to INIT.");

            telemetry.update();

            idle();
        }

        stopAll();
    }
}
