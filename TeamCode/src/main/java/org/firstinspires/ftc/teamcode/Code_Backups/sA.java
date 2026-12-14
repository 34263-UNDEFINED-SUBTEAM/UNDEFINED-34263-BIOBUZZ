//package org.firstinspires.ftc.teamcode.Code_Backups;
//
//import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;
//
//import com.qualcomm.hardware.limelightvision.Limelight3A;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import com.qualcomm.robotcore.hardware.CRServo;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.IMU;
//
//@Autonomous(name = "Shooting auto", group = "Autonomous")
//public class SA extends LinearOpMode {
//
//    private DcMotor nectarShooter;
//    private DcMotor pollenShooter;
//
//    private CRServo pollenTransition;
//    private CRServo nectarTransition;
//
//    private IMU imu;
//    private Limelight3A limelight;
//
//    //Shooter and transition settings
//    private static final double SHOOTER_POWER = 0.75;
//    private static final double POLLEN_TRANSITION_POWER = 1.0;
//    private static final double NECTAR_TRANSITION_POWER = 1.0;
//    private static final long SHOOTING_TIME_MS = 10000;
//
//    // Limelight
//    private static final int LIMELIGHT_PIPELINE = 0;
//    private static final double MAX_RESULT_AGE_MS = 250.0;
//
//    // Drive calibration
//    private static final double TICKS_PER_INCH = 41.81;
//    private static final double DRIVE_POWER = 0.25;
//
//    // Drive safety
//    private static final double DRIVE_TIMEOUT_BASE = 1.5;
//    private static final double DRIVE_TIMEOUT_PER_INCH = 0.125;
//    private static final long MOTOR_STALL_TIMEOUT_MS = 750;
//
//    // IMU turning
//    private static final double TURN_MAX_POWER = 0.18;
//    private static final double TURN_MIN_POWER = 0.10;
//    private static final double TURN_KP = 0.008;
//    private static final double TURN_TOLERANCE_DEG = 2.0;
//    private static final double TURN_TIMEOUT_SECONDS = 6.0;
//
//    @Override
//    public void runOpMode() throws InterruptedException {
//
//    }
//}
//    @Override
//    public void runOpMode() {
//
//        initializeHardware();
//
//        telemetry.addLine("LA READY");
//        telemetry.addLine("Pinpoint disabled - using Control Hub IMU");
//        telemetry.addLine("1. Shooter and transitions for 10 seconds");
//        telemetry.addLine("2. Drive forward 132 inches");
//        telemetry.addLine("3. Turn left 90 degrees");
//        telemetry.addLine("4. Drive forward 24 inches");
//        telemetry.addLine("Limelight does not control movement");
//        telemetry.update();
//
//        waitForStart();
//
//        }
////         {
////
////            // STEP 1: RUN ALL THREE MECHANISMS FOR 10 SECONDS
////
////            telemetry.addLine("RUNNING SHOOTER AND TRANSITIONS");
////            telemetry.update();
////
////            if (!runShootingMechanisms()) {
////            }
////
////            sleep(250);
////
////            if (!opModeIsActive());
////
////        }  {
////            limelight.stop();
////        }
////
////    private void initializeHardware() {
////        nectarShooter = hardwareMap.get(DcMotor.class, "nectar-shooter");
////        pollenShooter = hardwareMap.get(DcMotor.class, "pollen_shooter");
////
////        pollenTransition = hardwareMap.get(CRServo.class, "pollen_transition");
////        nectarTransition = hardwareMap.get(CRServo.class, "nectar_transition");
////
////        imu = hardwareMap.get(IMU.class, "imu");
////
////        limelight = hardwareMap.get(Limelight3A.class, "limelight");
////
////
////        // DRIVE MOTOR DIRECTIONS
////
////        setDriveZeroPowerBehavior();
////        setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);
////
////
////        // SHOOTER AND TRANSITIONS
////
////        pollenShooter.setPower(0);
////        pollenShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
////
////        pollenTransition.setPower(0);
////        nectarTransition.setPower(0);
////
////
////        // CONTROL HUB IMU
////        // Hub mounting: Logo RIGHT, USB UP
////
////        RevHubOrientationOnRobot orientation =
////                new RevHubOrientationOnRobot(
////                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
////                        RevHubOrientationOnRobot.UsbFacingDirection.UP
////                );
////
////        imu.initialize(new IMU.Parameters(orientation));
////        imu.resetYaw();
////
////
////        // LIMELIGHT
////
////        limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
////        limelight.start();
////
////        stopAll();
////    }
////
////    private boolean runShootingMechanisms() {
////
////        long startTime = System.currentTimeMillis();
////
////        pollenShooter.setPower(SHOOTER_POWER);
////        pollenTransition.setPower(POLLEN_TRANSITION_POWER);
////        nectarTransition.setPower(NECTAR_TRANSITION_POWER);
////
////        while (opModeIsActive()) {
////
////            long elapsed = System.currentTimeMillis() - startTime;
////
////            if (elapsed >= SHOOTING_TIME_MS) {
////                break;
////            }
////
////            telemetry.addLine("SHOOTING");
////            telemetry.addData("Shooter power", "75 percent");
////            telemetry.addData("Pollen transition", "Running");
////            telemetry.addData("Nectar transition", "Running");
////
////            telemetry.addData(
////                    "Time remaining",
////                    "%.1f seconds",
////                    (SHOOTING_TIME_MS - elapsed) / 1000.0
////            );
////
////            addLimelightTelemetry();
////
////            telemetry.update();
////
////            idle();
////        }
////
////        stopShootingMechanisms();
////
////        return opModeIsActive();
////    }
////
////    private boolean hasAprilTag() {
////
////        LLResult result = limelight.getLatestResult();
////
////        if (result == null || !result.isValid()) {
////            return false;
////        }
////
////        if (limelight.getTimeSinceLastUpdate() > MAX_RESULT_AGE_MS) {
////            return false;
////        }
////
////        List<LLResultTypes.FiducialResult> fiducials =
////                result.getFiducialResults();
////
////        return fiducials != null && !fiducials.isEmpty();
////    }
////
////    private void addLimelightTelemetry() {
////
////        LLResult result = limelight.getLatestResult();
////
////        boolean visible = hasAprilTag();
////
////        telemetry.addData(
////                "Limelight",
////                visible ? "AprilTag detected" : "No AprilTag"
////        );
////
////        if (visible && result != null) {
////            telemetry.addData(
////                    "AprilTags found",
////                    result.getFiducialResults().size()
////            );
////        }
////    }
////
////    private void stopShootingMechanisms() {
////
////        pollenShooter.setPower(0);
////        pollenTransition.setPower(0);
////        nectarTransition.setPower(0);
////    }
////
////    private boolean driveDistance(double inches) {
////
////        if (inches == 0) {
////            stopDrive();
////            return true;
////        }
////
////        DcMotor[] motors = getDriveMotors();
////
////        int targetTicks = (int) Math.round(inches * TICKS_PER_INCH);
////
////        int[] lastPositions = new int[4];
////        long[] lastProgressTimes = new long[4];
////
////        long startTime = System.currentTimeMillis();
////
////        double timeoutSeconds =
////                DRIVE_TIMEOUT_BASE + Math.abs(inches) * DRIVE_TIMEOUT_PER_INCH;
////
////        for (int i = 0; i < motors.length; i++) {
////
////            int current = motors[i].getCurrentPosition();
////
////            motors[i].setTargetPosition(current + targetTicks);
////
////            lastPositions[i] = current;
////            lastProgressTimes[i] = startTime;
////
////            motors[i].setMode(DcMotor.RunMode.RUN_TO_POSITION);
////        }
////
////        for (DcMotor motor : motors) {
////            motor.setPower(DRIVE_POWER);
////        }
////
////        boolean successful = false;
////
////        while (opModeIsActive() && anyMotorBusy(motors)) {
////
////            long now = System.currentTimeMillis();
////
////            double elapsed = (now - startTime) / 1000.0;
////
////            if (elapsed >= timeoutSeconds) {
////                telemetry.addLine("DRIVE TIMEOUT - STOPPING");
////                telemetry.update();
////                break;
////            }
////
////            boolean stalled = false;
////
////            for (int i = 0; i < motors.length; i++) {
////
////                int current = motors[i].getCurrentPosition();
////
////                if (Math.abs(current - lastPositions[i]) >= 2) {
////
////                    lastPositions[i] = current;
////                    lastProgressTimes[i] = now;
////
////                } else if (motors[i].isBusy()
////                        && now - lastProgressTimes[i] > MOTOR_STALL_TIMEOUT_MS) {
////
////                    stalled = true;
////                }
////            }
////
////            if (stalled) {
////                telemetry.addLine("MOTOR STALL DETECTED - STOPPING");
////                telemetry.update();
////                break;
////            }
////
////            telemetry.addData("Drive distance", "%.1f inches", inches);
////            telemetry.addData("Target ticks", targetTicks);
////
////            telemetry.addData("FL position", motors[0].getCurrentPosition());
////            telemetry.addData("FR position", motors[1].getCurrentPosition());
////            telemetry.addData("BL position", motors[2].getCurrentPosition());
////            telemetry.addData("BR position", motors[3].getCurrentPosition());
////
////            telemetry.addData(
////                    "Elapsed",
////                    "%.2f / %.2f seconds",
////                    elapsed,
////                    timeoutSeconds
////            );
////
////            addLimelightTelemetry();
////
////            telemetry.update();
////
////            idle();
////        }
////
////        if (opModeIsActive() && !anyMotorBusy(motors)) {
////            successful = true;
////        }
////
////        if (pollenShooter != null) {
////            pollenShooter.setPower(0);
////        }
////
////        if (pollenTransition != null) {
////            pollenTransition.setPower(0);
////        }
////
////        if (nectarTransition != null) {
////            nectarTransition.setPower(0);
////        }
////    }
////}
////
////
////    // HARDWARE INITIALIZATION
////
////
////// RUN SHOOTER AND BOTH TRANSITIONS FOR 10 SECONDS
////
////
////// APRILTAG DETECTION
////
////
////// SHOOTER AND TRANSITION CONTROL
////
////
////// ENCODER-BASED DRIVE
////    // Positive inches = forward
////    // Negative inches = reverse
