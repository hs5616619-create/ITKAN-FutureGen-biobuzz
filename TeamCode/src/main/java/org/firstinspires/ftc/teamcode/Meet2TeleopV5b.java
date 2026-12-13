package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/*
 * Meet2TeleopV5b = V5, but the flywheel speed is picked from the robot's DISTANCE to our hive basket:
 *   farther away = faster. Pick the alliance during INIT: CROSS = BLUE, CIRCLE = RED.
 *   The basket is the top or bottom one of our alliance, whichever half of the field (y) the robot is in.
 *   D-pad UP/DOWN (INIT and match) now adds/subtracts 25 to ALL distances (speedOffset).
 *   No auton pose (x, y unknown) = distance is useless, so it uses FIXED_VELOCITY instead.
 * V5 = V4a, but the flywheel speed is held with BANG-BANG instead of setVelocity:
 *   each loop, a flywheel motor gets FULL power if it is slower than the target and NO power if it is faster.
 *   Shooting is the same as V4a: no shot timing at all. While R2 is held, the stopper is OPEN and the transfer feeds whenever the
 *   flywheel is at target speed (between target - READY_BELOW and target + READY_ABOVE), and CLOSED the moment it isn't.
 *   L2 = intake, L1 = reverse transfer, R1 = reverse flywheel, CIRCLE = auto-aim, CROSS/TRIANGLE = flower down/up,
 *   SHARE = reset heading.
 *   TUNING during INIT and the match: D-pad UP/DOWN = flywheel speed +/-25.
 * Run an auton that saves the pose (PoseHandoff) before this, or x, y start at 0.
 */
@TeleOp(name = "Meet2TeleopV5b", group = "Teleop")
public class Meet2TeleopV5b extends OpMode {

    // ---- SPEED FROM DISTANCE ----
    // A straight line through two tuned points: NEAR_DIST inches -> NEAR_VELOCITY, FAR_DIST inches -> FAR_VELOCITY.
    // In between it's proportional; outside, it keeps going along the same line, but never below MIN or above MAX.
    // TUNE: shoot from close and far, use the D-pad to find the speed that scores, then put those numbers here
    //       (telemetry shows "distance to basket" and the speed it used).
    // ponytail: 2-point line. If the middle distances miss, change to a small table of 3-4 points.
    private static final double NEAR_DIST = 30, NEAR_VELOCITY = 1450;   // guess: auton shoots from ~30 in at 1450
    private static final double FAR_DIST  = 60, FAR_VELOCITY  = 1550;   // guess
    private static final double MIN_VELOCITY = 1350, MAX_VELOCITY = 1700;
    private static final double FIXED_VELOCITY = 1500;   // used when there's no auton pose
    private double speedOffset = 0;          // D-pad UP/DOWN +/-25, added on top
    private double targetVelocity = FIXED_VELOCITY;   // worked out every loop
    private double distanceToBasket = 0;
    private boolean poseKnown = false;       // true when we got the pose from auton
    private boolean blue = false;            // alliance, picked in INIT: CROSS = BLUE, CIRCLE = RED
    private static final double TRANSFER_POWER = -0.8;
    private static final double REVERSE_POWER  = 1.0;

    private static final double FLOWER_UP_POS   = 1.0;
    private static final double FLOWER_DOWN_POS = 0.6;
    private static final double STOPPER_CLOSED_POS = 0.7;
    private static final double STOPPER_OPEN_POS   = 0.0;

    // at speed = between target - READY_BELOW and target + READY_ABOVE
    private static final double READY_BELOW = 30;
    private static final double READY_ABOVE = 50;
    private boolean lastDpadUp, lastDpadDown;

    private static final boolean SWAP_BACK_MOTORS = false;
    // the Pedro heading that points away from the drivers (180 = driver on the left side, red parking lot)
    private static final double DRIVER_FORWARD_DEG = 180;

    // our hive baskets (same numbers as Hamza.java). Below FIELD_SPLIT_Y = bottom basket, above = top basket.
    private static final double FIELD_SPLIT_Y = 70;
    private static final Pose BLUE_BOTTOM = new Pose(84, 55, 0);
    private static final Pose BLUE_TOP    = new Pose(84, 81, 0);
    private static final Pose RED_BOTTOM  = new Pose(58, 57, 0);
    private static final Pose RED_TOP     = new Pose(58, 82, 0);
    // turn power per DEGREE of aim error
    private static final double AIM_KP = 0.02, AIM_MIN_TURN = 0.06, AIM_MAX_TURN = 0.8, AIMED_DEG = 1.0;

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor transferLeft, transferRight;
    private DcMotorEx shooterLeft, shooterRight;
    private Servo flowerServo1, flowerServo2;
    private Servo stopperServo;
    private PinpointLocalizer localizer;
    private String handoffStatus = "NO AUTON POSE (redeployed, power cycled, or teleop INIT'd twice?) -> x, y = 0";
    private boolean flowerIsDown = false;

    private boolean wasAtSpeed = false;   // for the rumble

    private CsvLog log;

    @Override
    public void init() {
        frontLeft    = hardwareMap.get(DcMotor.class, "fl");
        frontRight   = hardwareMap.get(DcMotor.class, "fr");
        backLeft     = hardwareMap.get(DcMotor.class, SWAP_BACK_MOTORS ? "br" : "bl");
        backRight    = hardwareMap.get(DcMotor.class, SWAP_BACK_MOTORS ? "bl" : "br");
        transferLeft  = hardwareMap.get(DcMotor.class, "tl");
        transferRight = hardwareMap.get(DcMotor.class, "tr");
        shooterLeft  = hardwareMap.get(DcMotorEx.class, "sl");
        shooterRight = hardwareMap.get(DcMotorEx.class, "sr");
        flowerServo1 = hardwareMap.get(Servo.class, "f1");
        flowerServo2 = hardwareMap.get(Servo.class, "f2");
        stopperServo = hardwareMap.get(Servo.class, "ss");

        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        if (!Double.isNaN(PoseHandoff.x)) {
            poseKnown = true;
            handoffStatus = String.format("GOT AUTON POSE: %.1f, %.1f, %.0f deg",
                    PoseHandoff.x, PoseHandoff.y, Math.toDegrees(PoseHandoff.headingRad));
            localizer.setPose(new Pose(PoseHandoff.x, PoseHandoff.y, PoseHandoff.headingRad));
            PoseHandoff.x = PoseHandoff.y = PoseHandoff.headingRad = Double.NaN;
        } else {
            // no auton: the way the robot faces now = forward (away from the drivers). x, y unknown (0, 0).
            localizer.setPose(new Pose(0, 0, Math.toRadians(DRIVER_FORWARD_DEG)));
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

        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        shooterLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        // RUN_WITHOUT_ENCODER: the hub does NOT control the speed, our bang-bang code does. getVelocity() still works.
        shooterLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // BRAKE so the transfer stops dead when a feed ends (FLOAT coasts a 2nd ball past the closing stopper)
        transferLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        setFlower(FLOWER_UP_POS);
        stopperServo.setPosition(STOPPER_CLOSED_POS);

        log = new CsvLog("teleop_v5b", "x,y,headingDeg,aimErrDeg,speedL,speedR,speed,atSpeed,r2,stopperUp,transferPower,battery,target,powerL,powerR,distance,offset");
        telemetry.addLine(handoffStatus);
        telemetry.addData("Log", log.status);
        telemetry.addLine("Ready. Press START.");
        telemetry.update();
    }

    // runs over and over between INIT and START
    @Override
    public void init_loop() {
        if (gamepad1.cross) blue = true;
        if (gamepad1.circle) blue = false;
        if (gamepad1.dpad_up && !lastDpadUp) speedOffset += 25;
        if (gamepad1.dpad_down && !lastDpadDown) speedOffset -= 25;
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;

        telemetry.addLine(handoffStatus);
        telemetry.addData("Log", log.status);
        telemetry.addData("ALLIANCE (CROSS = BLUE, CIRCLE = RED)", blue ? "BLUE" : "RED");
        telemetry.addData("Speed offset (D-pad U/D)", "%+.0f", speedOffset);
        telemetry.addLine("Ready. Press START.");
        telemetry.update();
    }

    @Override
    public void loop() {
        // ---- drive (field-centric) ----
        double y  = deadband(gamepad1.left_stick_y);
        double x  = deadband(-gamepad1.left_stick_x);
        double rx = deadband(gamepad1.right_stick_x);

        localizer.update();
        Pose pose = localizer.state().pose();
        if (gamepad1.share) localizer.setPose(new Pose(pose.x(), pose.y(), Math.toRadians(DRIVER_FORWARD_DEG)));
        double heading = pose.heading() - Math.toRadians(DRIVER_FORWARD_DEG);
        double fieldX = x * Math.cos(-heading) - y * Math.sin(-heading);
        double fieldY = x * Math.sin(-heading) + y * Math.cos(-heading);
        x = fieldX * 1.1;   // strafe correction goes AFTER the rotation
        y = fieldY;

        // ---- pick our basket: our alliance, top or bottom by which half of the field we're in ----
        boolean bottom = pose.y() < FIELD_SPLIT_Y;
        Pose target;
        if (blue) target = bottom ? BLUE_BOTTOM : BLUE_TOP;
        else target = bottom ? RED_BOTTOM : RED_TOP;

        // ---- flywheel speed from the distance to that basket ----
        distanceToBasket = Math.hypot(target.x() - pose.x(), target.y() - pose.y());
        if (poseKnown) targetVelocity = speedForDistance(distanceToBasket) + speedOffset;
        else targetVelocity = FIXED_VELOCITY + speedOffset;

        // ---- auto-aim at that basket (hold CIRCLE) ----
        double angleToTarget = Math.atan2(target.y() - pose.y(), target.x() - pose.x());
        double errorDeg = Math.toDegrees(AngleUnit.normalizeRadians(angleToTarget - pose.heading()));
        boolean aimed = Math.abs(errorDeg) < AIMED_DEG;
        if (gamepad1.circle) {
            double turn = AIM_KP * errorDeg + Math.copySign(AIM_MIN_TURN, errorDeg);
            rx = aimed ? 0 : -Math.max(-AIM_MAX_TURN, Math.min(AIM_MAX_TURN, turn));
        }

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        frontLeft.setPower((y + x + rx) / denominator);
        backLeft.setPower((y - x + rx) / denominator);
        frontRight.setPower((y - x - rx) / denominator);
        backRight.setPower((y + x - rx) / denominator);

        // ---- shooting ----
        if (gamepad1.right_bumper) setShooterPower(-1.0);   // R1: reverse to clear a jam
        else bangBang(targetVelocity);

        if (gamepad1.dpad_up && !lastDpadUp) speedOffset += 25;
        if (gamepad1.dpad_down && !lastDpadDown) speedOffset -= 25;
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;

        double speed = shooterSpeed();
        boolean atSpeed = speed >= targetVelocity - READY_BELOW && speed <= targetVelocity + READY_ABOVE;
        boolean r2 = gamepad1.right_trigger > 0.1;

        // R2 held + flywheel at speed = stopper open and feeding. Anything else = stopper closed.
        boolean feeding = r2 && atSpeed && !gamepad1.right_bumper;
        stopperServo.setPosition(feeding ? STOPPER_OPEN_POS : STOPPER_CLOSED_POS);

        // L1 = reverse, feeding or L2 = forward, otherwise off
        if (gamepad1.left_bumper) setTransfer(REVERSE_POWER);
        else if (feeding || gamepad1.left_trigger > 0.1) setTransfer(TRANSFER_POWER);
        else setTransfer(0);

        // ---- flower ----
        if (gamepad1.cross) flowerIsDown = true;
        else if (gamepad1.triangle) flowerIsDown = false;
        setFlower(flowerIsDown ? FLOWER_DOWN_POS : FLOWER_UP_POS);

//        if (atSpeed && !wasAtSpeed) gamepad1.rumble(200);   // one buzz when the flywheel gets to speed
        wasAtSpeed = atSpeed;

        // ---- telemetry + log ----
        double vL = shooterLeft.getVelocity(), vR = shooterRight.getVelocity();
        telemetry.addLine(handoffStatus);
        telemetry.addData("x, y", "%.1f, %.1f", pose.x(), pose.y());
        telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("basket", (blue ? "BLUE " : "RED ") + (bottom ? "BOTTOM" : "TOP"));
        telemetry.addData("distance to basket (in)", poseKnown ? String.format("%.0f", distanceToBasket) : "unknown (no auton pose)");
        telemetry.addData("aim error (deg)", "%.1f %s", errorDeg, aimed ? "AIMED" : "");
        telemetry.addData("Shooter speed", (vL + vR) / 2.0);
        telemetry.addData("Shooter L / R", "%.0f / %.0f", vL, vR);
        telemetry.addData("Flywheel target", "%.0f", targetVelocity);
        telemetry.addData("Speed offset (D-pad U/D)", "%+.0f", speedOffset);
        telemetry.update();

        log.row(pose.x(), pose.y(), Math.toDegrees(pose.heading()), errorDeg, vL, vR, (vL + vR) / 2.0,
                atSpeed, r2, feeding, transferLeft.getPower(),
                hardwareMap.voltageSensor.iterator().next().getVoltage(), targetVelocity,
                shooterLeft.getPower(), shooterRight.getPower(), distanceToBasket, speedOffset);
    }

    // BANG-BANG: slower than the target = full power, at or above the target = no power (the wheel coasts).
    // Each motor is checked on its own.
    // ponytail: plain on/off. If the speed bounces too much, change the 0 to a small hold power (about 0.5).
    private void bangBang(double ticksPerSecond) {
        if (shooterLeft.getVelocity() < ticksPerSecond) shooterLeft.setPower(1.0);
        else shooterLeft.setPower(0);

        if (shooterRight.getVelocity() < ticksPerSecond) shooterRight.setPower(1.0);
        else shooterRight.setPower(0);
    }

    private double shooterSpeed() {
        return (shooterLeft.getVelocity() + shooterRight.getVelocity()) / 2.0;
    }

    // the straight line through (NEAR_DIST, NEAR_VELOCITY) and (FAR_DIST, FAR_VELOCITY), kept between MIN and MAX
    private double speedForDistance(double distance) {
        double v = NEAR_VELOCITY + (distance - NEAR_DIST) * (FAR_VELOCITY - NEAR_VELOCITY) / (FAR_DIST - NEAR_DIST);
        return Math.max(MIN_VELOCITY, Math.min(MAX_VELOCITY, v));
    }

    private double deadband(double v) {
        return Math.abs(v) < 0.08 ? 0 : v;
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
        if (log != null) log.close();
    }
}
