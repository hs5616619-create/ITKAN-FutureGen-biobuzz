
package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

abstract class Hamza extends OpMode {

    // Alliance selection is supplied by the two separate OpModes.
    protected abstract boolean isBlueAlliance();

    private static final double TRANSFER_POWER = -0.8;
    private static final double REVERSE_POWER = 1.0;

    private static final double TARGET_SHOOTER_VELOCITY = 1600.0;

    private static final double FLOWER_UP_POS = 1.0;
    private static final double FLOWER_DOWN_POS = 0.6;

    private static final double STOPPER_CLOSED_POS = 0.7;
    private static final double STOPPER_OPEN_POS = 0.0;

    private static final double VELOCITY_TOLERANCE = 100;
    private static final double STEADY_MS = 150;
    private static final double BACKOFF_MS = 150;
    private static final double BACKOFF_POWER = 0.3;
    private static final double FEED_MS = 200;
    private static final double MIN_CLOSED_MS = 300;

    private static final boolean SWAP_BACK_MOTORS = false;

    private static final double DRIVER_FORWARD_DEG = 180;

    private static final double FIELD_SPLIT_Y = 70;

    // Your actual BioBuzz basket coordinates.
    private static final Pose BLUE_BOTTOM = new Pose(84, 55, 0);
    private static final Pose BLUE_TOP = new Pose(84, 81, 0);

    private static final Pose RED_BOTTOM = new Pose(58, 57, 0);
    private static final Pose RED_TOP = new Pose(58, 82, 0);

    // Auto-aim tuning.
    private static final double AIM_KP = 0.02;
    private static final double AIM_MIN_TURN = 0.06;
    private static final double AIM_MAX_TURN = 0.8;
    private static final double AIMED_DEG = 1.0;

    private static final Pose RESET_POSE =
            new Pose(9, 9, Math.toRadians(0));

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor transferLeft, transferRight;

    private DcMotorEx shooterLeft, shooterRight;

    private Servo flowerServo1, flowerServo2;
    private Servo stopperServo;

    private PinpointLocalizer localizer;

    private boolean flowerIsDown = false;
    private boolean shareWasPressed = false;

    private boolean wasReady = false;

    private boolean stopperOpen = false;

    private final ElapsedTime steadyTimer = new ElapsedTime();
    private final ElapsedTime stopperTimer = new ElapsedTime();

    private boolean hasAutonPose = false;

    private Pose target;
    private String targetName = "Unknown";

    @Override
    public void init() {

        frontLeft = hardwareMap.get(DcMotor.class, "fl");
        frontRight = hardwareMap.get(DcMotor.class, "fr");

        backLeft = hardwareMap.get(
                DcMotor.class,
                SWAP_BACK_MOTORS ? "br" : "bl"
        );

        backRight = hardwareMap.get(
                DcMotor.class,
                SWAP_BACK_MOTORS ? "bl" : "br"
        );

        transferLeft = hardwareMap.get(DcMotor.class, "tl");
        transferRight = hardwareMap.get(DcMotor.class, "tr");

        shooterLeft = hardwareMap.get(DcMotorEx.class, "sl");
        shooterRight = hardwareMap.get(DcMotorEx.class, "sr");

        flowerServo1 = hardwareMap.get(Servo.class, "f1");
        flowerServo2 = hardwareMap.get(Servo.class, "f2");

        stopperServo = hardwareMap.get(Servo.class, "ss");

        // Pedro Pinpoint localization.
        localizer = new PinpointLocalizer(
                hardwareMap,
                Constants.localizerConfig
        );

        // Receive autonomous pose if available.
        if (!Double.isNaN(PoseHandoff.x)) {

            localizer.setPose(
                    new Pose(
                            PoseHandoff.x,
                            PoseHandoff.y,
                            PoseHandoff.headingRad
                    )
            );

            hasAutonPose = true;

            PoseHandoff.x = Double.NaN;
            PoseHandoff.y = Double.NaN;
            PoseHandoff.headingRad = Double.NaN;

        } else {

            // No autonomous pose available.
            localizer.setPose(
                    new Pose(
                            0,
                            0,
                            Math.toRadians(DRIVER_FORWARD_DEG)
                    )
            );

            hasAutonPose = false;
        }

        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);

        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);

        shooterLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterRight.setDirection(DcMotorSimple.Direction.REVERSE);

        transferLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        transferRight.setDirection(DcMotorSimple.Direction.FORWARD);

        flowerServo1.setDirection(Servo.Direction.FORWARD);
        flowerServo2.setDirection(Servo.Direction.REVERSE);

        stopperServo.setDirection(Servo.Direction.FORWARD);

        for (DcMotor motor : new DcMotor[]{
                frontLeft, frontRight, backLeft, backRight
        }) {
            motor.setZeroPowerBehavior(
                    DcMotor.ZeroPowerBehavior.BRAKE
            );

            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        shooterLeft.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        shooterRight.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        shooterLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        setFlower(FLOWER_UP_POS);

        stopperServo.setPosition(STOPPER_CLOSED_POS);

        stopperTimer.reset();
        steadyTimer.reset();

        telemetry.addData(
                "Alliance",
                isBlueAlliance() ? "BLUE" : "RED"
        );

        telemetry.addLine("Ready. Press START.");
        telemetry.update();
    }

    @Override
    public void loop() {

        // =========================================
        // 1. READ JOYSTICKS
        // =========================================

        double y = deadband(gamepad1.left_stick_y);
        double x = deadband(-gamepad1.left_stick_x);
        double rx = deadband(gamepad1.right_stick_x);

        // =========================================
        // 2. UPDATE PEDRO LOCALIZATION
        // =========================================

        if (gamepad1.share && !shareWasPressed) {
            localizer.setPose(RESET_POSE);
            hasAutonPose = true;
        }

        shareWasPressed = gamepad1.share;

        localizer.update();

        Pose pose = localizer.state().pose();

        double heading = pose.heading()
                - Math.toRadians(DRIVER_FORWARD_DEG);

        // =========================================
        // 3. FIELD-CENTRIC DRIVING
        // =========================================

        double fieldX =
                x * Math.cos(-heading)
                        - y * Math.sin(-heading);

        double fieldY =
                x * Math.sin(-heading)
                        + y * Math.cos(-heading);

        x = fieldX * 1.1;
        y = fieldY;

        // =========================================
        // 4. SELECT ALLIANCE BASKET
        // =========================================

        if (isBlueAlliance()) {

            if (pose.y() < FIELD_SPLIT_Y) {
                target = BLUE_BOTTOM;
                targetName = "BLUE BOTTOM";
            } else {
                target = BLUE_TOP;
                targetName = "BLUE TOP";
            }

        } else {

            if (pose.y() < FIELD_SPLIT_Y) {
                target = RED_BOTTOM;
                targetName = "RED BOTTOM";
            } else {
                target = RED_TOP;
                targetName = "RED TOP";
            }
        }

        // =========================================
        // 5. CALCULATE AUTO-AIM
        // =========================================

        double angleToTarget = Math.atan2(
                target.y() - pose.y(),
                target.x() - pose.x()
        );

        double errorDeg = Math.toDegrees(
                AngleUnit.normalizeRadians(
                        angleToTarget - pose.heading()
                )
        );

        boolean aimed = hasAutonPose &&
                Math.abs(errorDeg) < AIMED_DEG;

        // Circle activates automatic aiming.
        if (gamepad1.circle) {

            double turn = AIM_KP * errorDeg
                    + Math.copySign(AIM_MIN_TURN, errorDeg);

            rx = aimed ? 0 :
                    -Math.max(
                            -AIM_MAX_TURN,
                            Math.min(AIM_MAX_TURN, turn)
                    );
        }

        // =========================================
        // 6. DRIVE MOTORS
        // =========================================

        double denominator = Math.max(
                Math.abs(y) + Math.abs(x) + Math.abs(rx),
                1.0
        );

        frontLeft.setPower((y + x + rx) / denominator);
        backLeft.setPower((y - x + rx) / denominator);

        frontRight.setPower((y - x - rx) / denominator);
        backRight.setPower((y + x - rx) / denominator);

        // =========================================
        // 7. SHOOTER
        // =========================================

        if (gamepad1.right_bumper) {
            setShooterPower(-1.0);
        } else {
            setShooterVelocity(TARGET_SHOOTER_VELOCITY);
        }

        boolean ready =
                !gamepad1.right_bumper && shooterReady();

        boolean r2 = gamepad1.right_trigger > 0.1;

        // =========================================
        // 8. AUTOMATIC SHOOTING
        // =========================================

        if (stopperOpen) {

            if (!r2 ||
                    stopperTimer.milliseconds()
                            >= BACKOFF_MS + FEED_MS) {

                stopperOpen = false;

                stopperTimer.reset();
                steadyTimer.reset();
            }

        } else if (
                r2 &&
                        ready &&
                        aimed &&
                        stopperTimer.milliseconds() >= MIN_CLOSED_MS
        ) {

            stopperOpen = true;
            stopperTimer.reset();
        }

        stopperServo.setPosition(
                stopperOpen
                        ? STOPPER_OPEN_POS
                        : STOPPER_CLOSED_POS
        );

        boolean backingOff =
                stopperOpen &&
                        stopperTimer.milliseconds() < BACKOFF_MS;

        // =========================================
        // 9. TRANSFER / INTAKE
        // =========================================

        if (gamepad1.left_bumper) {

            setTransfer(REVERSE_POWER);

        } else if (backingOff) {

            setTransfer(BACKOFF_POWER);

        } else if (
                gamepad1.left_trigger > 0.1 || stopperOpen
        ) {

            setTransfer(TRANSFER_POWER);

        } else {

            setTransfer(0);
        }

        // =========================================
        // 10. FLOWER SERVO
        // =========================================

        if (gamepad1.cross) {
            flowerIsDown = true;
        } else if (gamepad1.triangle) {
            flowerIsDown = false;
        }

        setFlower(
                flowerIsDown
                        ? FLOWER_DOWN_POS
                        : FLOWER_UP_POS
        );

        // =========================================
        // 11. DRIVER FEEDBACK
        // =========================================

        if (ready && !wasReady) {
            gamepad1.rumble(200);
        }

        wasReady = ready;

        // =========================================
        // 12. TELEMETRY
        // =========================================

        telemetry.addData(
                "Alliance",
                isBlueAlliance() ? "BLUE" : "RED"
        );

        telemetry.addData(
                "Robot X",
                "%.2f", pose.x()
        );

        telemetry.addData(
                "Robot Y",
                "%.2f", pose.y()
        );

        telemetry.addData(
                "Field Half",
                pose.y() < FIELD_SPLIT_Y ? "BOTTOM" : "TOP"
        );

        telemetry.addData("Target", targetName);

        telemetry.addData(
                "Target X",
                "%.2f", target.x()
        );

        telemetry.addData(
                "Target Y",
                "%.2f", target.y()
        );

        telemetry.addData(
                "Aim Error",
                "%.2f degrees", errorDeg
        );

        telemetry.addData("Aimed", aimed);
        telemetry.addData("Auto Aim Active", gamepad1.circle);
        telemetry.addData("Shooter Ready", ready);
        telemetry.addData("Shooter Speed", shooterSpeed());
        telemetry.addData("Shooter L Vel", shooterLeft.getVelocity());
        telemetry.addData("Shooter R Vel", shooterRight.getVelocity());

        telemetry.addData("Auton Pose Received", hasAutonPose);

        telemetry.update();
    }

    // =========================================
    // HELPER METHODS
    // =========================================

    private void setShooterVelocity(double velocity) {
        shooterLeft.setVelocity(velocity);
        shooterRight.setVelocity(velocity);
    }

    private double shooterSpeed() {
        return (
                shooterLeft.getVelocity()
                        + shooterRight.getVelocity()
        ) / 2.0;
    }

    private boolean shooterReady() {

        double error = Math.abs(
                shooterSpeed() - TARGET_SHOOTER_VELOCITY
        );

        if (error > VELOCITY_TOLERANCE) {
            steadyTimer.reset();
        }

        return steadyTimer.milliseconds() >= STEADY_MS;
    }

    private double deadband(double value) {
        return Math.abs(value) < 0.08 ? 0 : value;
    }

    private void setTransfer(double power) {
        transferLeft.setPower(power);
        transferRight.setPower(power);
    }

    private void setShooterPower(double power) {
        shooterLeft.setPower(power);
        shooterRight.setPower(power);
    }

    private void setFlower(double position) {
        flowerServo1.setPosition(position);
        flowerServo2.setPosition(position);
    }

    @Override
    public void stop() {

        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);

        transferLeft.setPower(0);
        transferRight.setPower(0);

        shooterLeft.setPower(0);
        shooterRight.setPower(0);

        stopperServo.setPosition(STOPPER_CLOSED_POS);
    }
}
