package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/*
 * Meet2TeleopV4c = Meet2TeleopV4 + the transfer runs at FULL power the whole time R2 is held, so the balls are already
 *   pressed against the stopper and moving when it opens (idea: the flywheel has less work to do, so it slows down less).
 *   Hold R2: wait until the flywheel is steady at speed -> open stopper + feed FEED_MS -> close -> wait minClosedMs -> repeat.
 *   L2 = intake, L1 = reverse transfer, R1 = reverse flywheel, CIRCLE = auto-aim, CROSS/TRIANGLE = flower down/up,
 *   SHARE = reset heading.
 *   TUNING during INIT: D-pad RIGHT/LEFT = wait between shots +/-50 ms, R1/L1 = steady time +/-50 ms.
 *   TUNING during INIT and the match: D-pad UP/DOWN = flywheel speed +/-25.
 * Run an auton that saves the pose (PoseHandoff) before this, or x, y start at 0.
 */
@TeleOp(name = "Meet2TeleopV4c", group = "Teleop")
public class Meet2TeleopV4c extends OpMode {

    private double targetVelocity = 1500.0;   // flywheel ticks per second. During the match: D-pad UP/DOWN +/-25
    private static final double TRANSFER_POWER = -0.8;
    private static final double REVERSE_POWER  = 1.0;

    private static final double FLOWER_UP_POS   = 1.0;
    private static final double FLOWER_DOWN_POS = 0.6;
    private static final double STOPPER_CLOSED_POS = 0.7;
    private static final double STOPPER_OPEN_POS   = 0.0;

    // ready = speed between TARGET - READY_BELOW and TARGET + READY_ABOVE for steadyMs
    private static final double READY_BELOW = 30;
    private static final double READY_ABOVE = 50;
    private double steadyMs = 150;   // During INIT: R1/L1 +/-50
    // stopper open + transfer feeding this long = one ball. 2+ balls per shot: lower it. Ball doesn't leave: raise it.
    private static final double FEED_MS = 100;
    // stopper stays closed at least this long between shots (flywheel recovers). Weak 2nd/3rd shot: raise it.
    private double minClosedMs = 500;   // During INIT: D-pad RIGHT/LEFT +/-50
    private boolean lastDpadUp, lastDpadDown, lastDpadLeft, lastDpadRight, lastR1, lastL1;

    private static final boolean SWAP_BACK_MOTORS = false;
    // the Pedro heading that points away from the drivers (180 = driver on the left side, red parking lot)
    private static final double DRIVER_FORWARD_DEG = 180;

    private static final double FIELD_CENTER = 72;
    // TUNE on a real field: the point inside each basket to aim at
    private static final Pose BASKET_BOTTOM_LEFT  = new Pose(66, 66, 0);
    private static final Pose BASKET_BOTTOM_RIGHT = new Pose(78, 66, 0);
    private static final Pose BASKET_TOP_LEFT     = new Pose(66, 78, 0);
    private static final Pose BASKET_TOP_RIGHT    = new Pose(78, 78, 0);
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

    private final ElapsedTime steadyTimer = new ElapsedTime();   // how long the flywheel has been at speed
    private boolean wasReady = false;                            // for the rumble
    private boolean shooting = false;                            // a shot is in progress
    private final ElapsedTime shotTimer = new ElapsedTime();     // time since the shot started
    private double lastShotSpeed = 0;                            // flywheel speed when the last shot started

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
        shooterLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // BRAKE so the transfer stops dead when a feed ends (FLOAT coasts a 2nd ball past the closing stopper)
        transferLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        setFlower(FLOWER_UP_POS);
        stopperServo.setPosition(STOPPER_CLOSED_POS);

        log = new CsvLog("teleop_v4c", "x,y,headingDeg,aimErrDeg,speedL,speedR,speed,ready,r2,shooting,shotStarted,shotMs,stopperUp,transferPower,battery,target,minClosedMs,steadyMs");
        telemetry.addLine(handoffStatus);
        telemetry.addData("Log", log.status);
        telemetry.addLine("Ready. Press START.");
        telemetry.update();
    }

    // runs over and over between INIT and START
    @Override
    public void init_loop() {
        if (gamepad1.dpad_right && !lastDpadRight) minClosedMs += 50;
        if (gamepad1.dpad_left && !lastDpadLeft) minClosedMs = Math.max(0, minClosedMs - 50);
        lastDpadRight = gamepad1.dpad_right;
        lastDpadLeft = gamepad1.dpad_left;

        if (gamepad1.right_bumper && !lastR1) steadyMs += 50;
        if (gamepad1.left_bumper && !lastL1) steadyMs = Math.max(0, steadyMs - 50);
        lastR1 = gamepad1.right_bumper;
        lastL1 = gamepad1.left_bumper;

        if (gamepad1.dpad_up && !lastDpadUp) targetVelocity += 25;
        if (gamepad1.dpad_down && !lastDpadDown) targetVelocity -= 25;
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;

        telemetry.addLine(handoffStatus);
        telemetry.addData("Log", log.status);
        telemetry.addData("Flywheel target (D-pad U/D)", "%.0f", targetVelocity);
        telemetry.addData("Wait between shots (D-pad L/R)", "%.0f ms", minClosedMs);
        telemetry.addData("Steady time (R1/L1)", "%.0f ms", steadyMs);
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

        // ---- auto-aim at the basket in our quadrant (hold CIRCLE) ----
        boolean left = pose.x() < FIELD_CENTER, bottom = pose.y() < FIELD_CENTER;
        Pose target = left ? (bottom ? BASKET_BOTTOM_LEFT : BASKET_TOP_LEFT)
                           : (bottom ? BASKET_BOTTOM_RIGHT : BASKET_TOP_RIGHT);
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

        // either the driver is pressing right bumper to reverse the shooter and clear a jam, or the shooter is trying to maintain target velocity
        if (gamepad1.right_bumper) setShooterPower(-1.0);
        else setShooterVelocity(targetVelocity);

        // tuning for target velocity
        if (gamepad1.dpad_up && !lastDpadUp) targetVelocity += 25;
        if (gamepad1.dpad_down && !lastDpadDown) targetVelocity -= 25;
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;

        // ready = not holding right bumper (reverse) and shooterReady (shooter has stayed at target velocity for steadyMs)
        boolean ready = !gamepad1.right_bumper && shooterReady();
        boolean r2 = gamepad1.right_trigger > 0.1;

        // t = how long ago the current shot started.
        // the first FEED_MS of a shot, the stopper is open and the transfer pushes a ball out
        // then, the stopper is closed for minClosedMs
        // After that the shot is over, and a new one can start.
        double t = shotTimer.milliseconds();
        boolean feeding = shooting && t < FEED_MS;
        if (feeding) steadyTimer.reset();   // a ball is going through: not steady until it's gone
        if (shooting && t >= FEED_MS + minClosedMs) shooting = false;

        boolean shotStarted = false;
        if (!shooting && r2 && ready) {
            shooting = true;
            shotTimer.reset();
            lastShotSpeed = shooterSpeed(); // used for telemetry only
            shotStarted = true; // used for the log only
        }
        stopperServo.setPosition(feeding ? STOPPER_OPEN_POS : STOPPER_CLOSED_POS);

        // L1 = reverse; R2 held, feeding, or L2 = forward; otherwise off
        if (gamepad1.left_bumper) setTransfer(REVERSE_POWER);
        else if (r2 || feeding || gamepad1.left_trigger > 0.1) setTransfer(TRANSFER_POWER);
        else setTransfer(0);

        // ---- flower ----
        if (gamepad1.cross) flowerIsDown = true;
        else if (gamepad1.triangle) flowerIsDown = false;
        setFlower(flowerIsDown ? FLOWER_DOWN_POS : FLOWER_UP_POS);

        if (ready && !wasReady) gamepad1.rumble(200);   // one buzz when the shooter becomes ready
        wasReady = ready;

        // ---- telemetry + log ----
        double vL = shooterLeft.getVelocity(), vR = shooterRight.getVelocity();
        telemetry.addLine(handoffStatus);
        telemetry.addData("x, y", "%.1f, %.1f", pose.x(), pose.y());
        telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("quadrant", (bottom ? "BOTTOM" : "TOP") + "-" + (left ? "LEFT" : "RIGHT"));
        telemetry.addData("aim error (deg)", "%.1f %s", errorDeg, aimed ? "AIMED" : "");
        telemetry.addData("Shooter speed", (vL + vR) / 2.0);
        telemetry.addData("Shooter L / R", "%.0f / %.0f", vL, vR);
        telemetry.addData("Speed at last shot", "%.0f", lastShotSpeed);
        telemetry.addData("Flywheel target (D-pad U/D)", "%.0f", targetVelocity);
        telemetry.addData("Wait between shots", "%.0f ms", minClosedMs);
        telemetry.addData("Steady time", "%.0f ms", steadyMs);
        telemetry.update();

        log.row(pose.x(), pose.y(), Math.toDegrees(pose.heading()), errorDeg, vL, vR, (vL + vR) / 2.0,
                ready, r2, shooting, shotStarted, t, feeding, transferLeft.getPower(),
                hardwareMap.voltageSensor.iterator().next().getVoltage(), targetVelocity, minClosedMs, steadyMs);
    }

    private void setShooterVelocity(double ticksPerSecond) {
        shooterLeft.setVelocity(ticksPerSecond);
        shooterRight.setVelocity(ticksPerSecond);
    }

    private double shooterSpeed() {
        return (shooterLeft.getVelocity() + shooterRight.getVelocity()) / 2.0;
    }

    // true once the speed has stayed inside the ready band for steadyMs
    private boolean shooterReady() {
        double speed = shooterSpeed();
        if (speed < targetVelocity - READY_BELOW || speed > targetVelocity + READY_ABOVE) steadyTimer.reset();
        return steadyTimer.milliseconds() >= steadyMs;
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
