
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
    // DRIVE SETTINGS
    // =========================================

    private static final double DRIVE_POWER = 0.75;
    private static final double DRIVE_TOLERANCE = 0.5;
    private static final double DRIVE_OVERRUN_MARGIN = 2.0;
    private static final double DRIVE_TIMEOUT_SECONDS = 25.0;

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
    // DIAGNOSTICS
    // =========================================

    private String lastDriveStopReason = "NOT STARTED";
    private String lastTurnStopReason = "NOT STARTED";

    private double lastDriveTarget = 0.0;
    private double lastDriveDistance = 0.0;
    private double lastDriveStartX = 0.0;
    private double lastDriveEndX = 0.0;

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
        telemetry.addLine("Shooter: 49% / 15 seconds");
        telemetry.addLine("Transition: starts at 8 seconds");
        telemetry.addLine("First drive: 9.8 feet");
        telemetry.addLine("Turn: 90 degrees left");
        telemetry.addLine("Final drive: 6 feet");
        telemetry.addLine("Drive power: maximum 75%");
        telemetry.update();

        waitForStart();

        if (!opModeIsActive()) {
            stopAll();
            return;
        }

        try {

            // STEP 1: SHOOTERS

            telemetry.addLine("STARTING SHOOTERS");
            telemetry.update();

            runShooterSequence();

            if (!opModeIsActive()) return;

            sleep(300);

            // STEP 2: FIRST DRIVE

            telemetry.addLine("DRIVING 9.8 FEET");
            telemetry.update();

            if (!driveForward(FIRST_DRIVE_INCHES)) {
                reportFailure("First drive failed");
                return;
            }

            if (!opModeIsActive()) return;

            sleep(300);

            // STEP 3: TURN LEFT

            telemetry.addLine("TURNING LEFT 90 DEGREES");
            telemetry.update();

            if (!turnLeft(TURN_LEFT_DEGREES)) {
                reportFailure("Turn failed");
                return;
            }

            if (!opModeIsActive()) return;

            sleep(300);

            // STEP 4: PARKING DRIVE

            telemetry.addLine("DRIVING 6 FEET TO PARK");
            telemetry.update();

            if (!driveForward(FINAL_DRIVE_INCHES)) {
                reportFailure("Final parking drive failed");
                return;
            }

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
                    "Shooter power", "49 percent");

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
    // PINPOINT DRIVE CONTROLLER
    // No encoder-based failure gate
    // =========================================

    private boolean driveForward(double targetInches) {

        pinpoint.update();

        double startX =
                pinpoint.getPosX(DistanceUnit.INCH);

        long startTime = System.currentTimeMillis();

        int settledLoops = 0;

        boolean reachedTarget = false;

        String stopReason = "INTERRUPTED";

        double currentX = startX;
        double traveled = 0.0;

        lastDriveTarget = targetInches;
        lastDriveStartX = startX;
        lastDriveStopReason = "RUNNING";

        while (opModeIsActive()) {

            pinpoint.update();

            currentX =
                    pinpoint.getPosX(DistanceUnit.INCH);

            traveled = currentX - startX;

            double remaining = targetInches - traveled;

            double elapsed =
                    (System.currentTimeMillis() - startTime) / 1000.0;

            // TARGET REACHED

            if (Math.abs(remaining) <= DRIVE_TOLERANCE) {

                stopDrive();

                settledLoops++;

                if (settledLoops >= 5) {

                    reachedTarget = true;
                    stopReason = "TARGET REACHED";
                    break;
                }

            } else {

                settledLoops = 0;

                // OVERRUN PROTECTION

                if (traveled >= targetInches + DRIVE_OVERRUN_MARGIN) {

                    stopReason = "DISTANCE OVERRUN";
                    break;
                }

                // DRIVE POWER CONTROL

                double power = Math.min(
                        DRIVE_POWER,
                        Math.abs(remaining) * 0.035
                );

                power = Math.max(0.07, power);

                double heading =
                        pinpoint.getHeading(AngleUnit.DEGREES);

                double correction = clip(
                        -heading * 0.006,
                        -0.06,
                        0.06
                );

                setDrivePower(
                        power - correction,
                        power + correction,
                        power - correction,
                        power + correction
                );
            }

            if (elapsed >= DRIVE_TIMEOUT_SECONDS) {

                stopReason = "DRIVE TIMEOUT";
                break;
            }

            telemetry.addLine("PINPOINT DRIVE");

            telemetry.addData(
                    "Target", "%.2f inches", targetInches);

            telemetry.addData(
                    "Distance traveled", "%.2f inches", traveled);

            telemetry.addData(
                    "Remaining", "%.2f inches", remaining);

            telemetry.addData(
                    "Heading",
                    "%.2f degrees",
                    pinpoint.getHeading(AngleUnit.DEGREES));

            telemetry.addData(
                    "Power ceiling", "75 percent");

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

        lastDriveDistance =
                lastDriveEndX - startX;

        lastDriveStopReason = stopReason;

        telemetry.addLine("DRIVE COMPLETE");

        telemetry.addData(
                "Stop reason", stopReason);

        telemetry.addData(
                "Requested", "%.2f inches", targetInches);

        telemetry.addData(
                "Measured", "%.2f inches", lastDriveDistance);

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

        double targetHeading = startHeading + degrees;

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

            if (elapsed >= TURN_TIMEOUT) {

                lastTurnStopReason = "TURN TIMEOUT";
                break;
            }

            telemetry.addLine("TURNING");

            telemetry.addData(
                    "Start heading", "%.2f", startHeading);

            telemetry.addData(
                    "Target heading", "%.2f", targetHeading);

            telemetry.addData(
                    "Current heading", "%.2f", currentHeading);

            telemetry.addData(
                    "Error", "%.2f", error);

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

            telemetry.addLine("AUTONOMOUS STOPPED");

            telemetry.addData("Failure", message);

            telemetry.addData(
                    "Last drive status", lastDriveStopReason);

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
