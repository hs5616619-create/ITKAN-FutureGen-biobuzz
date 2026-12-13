package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Everything the old Meet2TeleopV5a did, plus a servo turret that always points at the hive.
 * Not an OpMode on its own (no @TeleOp). TeleopRed and TeleopBlue extend this.
 */
public abstract class TurretTeleop extends OpMode {

    // ---- what red / blue change ----
    protected abstract double driverForwardDeg();   // Pedro heading that points away from the drivers
    protected abstract Pose hiveTop();              // hive on the top half (y > 72)
    protected abstract Pose hiveBottom();           // hive on the bottom half (y < 72)
    protected abstract String logName();

    // ---- turret (TUNE ALL OF THESE ON THE ROBOT) ----
    private static final String TURRET_SERVO_NAME = "turret";
    // servo position when the turret points straight out the front of the robot
    private static final double TURRET_CENTER_POS = 0.5;
    // how many degrees the TURRET turns when the servo goes 0 -> 1 (includes gear ratio).
    // 180 deg servo with 1:1 = 180. 300 deg servo with 1:1 = 300. With a 2:1 reduction, halve it.
    private static final double TURRET_DEG_PER_UNIT = 180.0;
    // flip to -1 if the turret turns the wrong way
    private static final double TURRET_SIGN = 1.0;
    // keep the servo away from its ends / wires / frame
    private static final double TURRET_MIN_POS = 0.0;
    private static final double TURRET_MAX_POS = 1.0;
    // stay on the same hive until you are this many inches past the midline (stops flip-flopping)
    private static final double MIDLINE_HYSTERESIS = 3.0;

    private Servo turretServo;
    private boolean aimTop = false;
    private boolean aimSideInit = false;
    private boolean turretAtLimit = false;

    // ---- same as before ----
    private double targetVelocity = 1500.0;   // flywheel ticks per second. D-pad UP/DOWN +/-25
    private static final double TRANSFER_POWER = -0.8;
    private static final double REVERSE_POWER  = 1.0;

    private static final double FLOWER_UP_POS   = 1.0;
    private static final double FLOWER_DOWN_POS = 0.6;
    private static final double STOPPER_CLOSED_POS = 0.7;
    private static final double STOPPER_OPEN_POS   = 0.0;

    private static final double READY_BELOW = 0;
    private static final double READY_ABOVE = 50;
    private boolean lastDpadUp, lastDpadDown;

    private static final boolean SWAP_BACK_MOTORS = false;
    private static final double FIELD_CENTER = 72;
    // CIRCLE (optional): turns the whole robot to put the hive straight ahead, e.g. if the turret is at its limit
    private static final double AIM_KP = 0.02, AIM_MIN_TURN = 0.06, AIM_MAX_TURN = 0.8, AIMED_DEG = 1.0;

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor transferLeft, transferRight;
    private DcMotorEx shooterLeft, shooterRight;
    private Servo flowerServo1, flowerServo2;
    private Servo stopperServo;
    private PinpointLocalizer localizer;
    private String handoffStatus = "NO AUTON POSE (redeployed, power cycled, or teleop INIT'd twice?) -> x, y = 0";
    private boolean flowerIsDown = false;

    private boolean wasAtSpeed = false;

    private static final double MIN_CLOSED_MS = 150;
    private final ElapsedTime closedTimer = new ElapsedTime();
    private boolean wasFeeding = false;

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
        turretServo  = hardwareMap.get(Servo.class, TURRET_SERVO_NAME);

        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        if (!Double.isNaN(PoseHandoff.x)) {
            handoffStatus = String.format("GOT AUTON POSE: %.1f, %.1f, %.0f deg",
                    PoseHandoff.x, PoseHandoff.y, Math.toDegrees(PoseHandoff.headingRad));
            localizer.setPose(new Pose(PoseHandoff.x, PoseHandoff.y, PoseHandoff.headingRad));
            PoseHandoff.x = PoseHandoff.y = PoseHandoff.headingRad = Double.NaN;
        } else {
            localizer.setPose(new Pose(0, 0, Math.toRadians(driverForwardDeg())));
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
        turretServo.setDirection(Servo.Direction.FORWARD);

        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        shooterLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        setFlower(FLOWER_UP_POS);
        stopperServo.setPosition(STOPPER_CLOSED_POS);
        turretServo.setPosition(TURRET_CENTER_POS);

        log = new CsvLog(logName(), "x,y,headingDeg,aimErrDeg,speedL,speedR,speed,atSpeed,r2,stopperUp,transferPower,battery,target,powerL,powerR,turretRelDeg,turretPos");
        telemetry.addLine(handoffStatus);
        telemetry.addData("Log", log.status);
        telemetry.addLine("Ready. Press START.");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_up && !lastDpadUp) targetVelocity += 25;
        if (gamepad1.dpad_down && !lastDpadDown) targetVelocity -= 25;
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;

        telemetry.addLine(handoffStatus);
        telemetry.addData("Log", log.status);
        telemetry.addData("Flywheel target (D-pad U/D)", "%.0f", targetVelocity);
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
        if (gamepad1.share) localizer.setPose(new Pose(pose.x(), pose.y(), Math.toRadians(driverForwardDeg())));
        double heading = pose.heading() - Math.toRadians(driverForwardDeg());
        double fieldX = x * Math.cos(-heading) - y * Math.sin(-heading);
        double fieldY = x * Math.sin(-heading) + y * Math.cos(-heading);
        x = fieldX * 1.1;
        y = fieldY;

        // ---- pick the hive: top half of the field -> top hive, bottom half -> bottom hive ----
        if (!aimSideInit) {
            aimTop = pose.y() >= FIELD_CENTER;
            aimSideInit = true;
        } else if (pose.y() > FIELD_CENTER + MIDLINE_HYSTERESIS) {
            aimTop = true;
        } else if (pose.y() < FIELD_CENTER - MIDLINE_HYSTERESIS) {
            aimTop = false;
        }
        Pose target = aimTop ? hiveTop() : hiveBottom();

        // ---- angle to the hive, measured from the front of the robot ----
        double angleToTarget = Math.atan2(target.y() - pose.y(), target.x() - pose.x());
        double errorDeg = Math.toDegrees(AngleUnit.normalizeRadians(angleToTarget - pose.heading()));
        boolean aimed = Math.abs(errorDeg) < AIMED_DEG;

        // ---- turret: always on, no button ----
        double rawPos = TURRET_CENTER_POS + TURRET_SIGN * errorDeg / TURRET_DEG_PER_UNIT;
        double turretPos = Math.max(TURRET_MIN_POS, Math.min(TURRET_MAX_POS, rawPos));
        turretAtLimit = Math.abs(rawPos - turretPos) > 1e-6;
        turretServo.setPosition(turretPos);

        // CIRCLE: optionally turn the robot so the hive is straight ahead (frees the turret if it is at a limit)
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

        if (gamepad1.dpad_up && !lastDpadUp) targetVelocity += 25;
        if (gamepad1.dpad_down && !lastDpadDown) targetVelocity -= 25;
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;

        double speed = shooterSpeed();
        boolean atSpeed = speed >= targetVelocity - READY_BELOW && speed <= targetVelocity + READY_ABOVE;
        boolean r2 = gamepad1.right_trigger > 0.1;

        // R2 held + flywheel at speed + turret NOT stuck at its limit = stopper open and feeding
        boolean feeding = r2 && atSpeed && !turretAtLimit && !gamepad1.right_bumper;
        if (!wasFeeding && closedTimer.milliseconds() < MIN_CLOSED_MS) feeding = false;
        if (wasFeeding && !feeding) closedTimer.reset();
        wasFeeding = feeding;
        stopperServo.setPosition(feeding ? STOPPER_OPEN_POS : STOPPER_CLOSED_POS);

        if (gamepad1.left_bumper) setTransfer(REVERSE_POWER);
        else if (feeding || gamepad1.left_trigger > 0.1) setTransfer(TRANSFER_POWER);
        else setTransfer(0);

        // ---- flower ----
        if (gamepad1.cross) flowerIsDown = true;
        else if (gamepad1.triangle) flowerIsDown = false;
        setFlower(flowerIsDown ? FLOWER_DOWN_POS : FLOWER_UP_POS);

        if (atSpeed && !wasAtSpeed) gamepad1.rumble(200);
        wasAtSpeed = atSpeed;

        // ---- telemetry + log ----
        double vL = shooterLeft.getVelocity(), vR = shooterRight.getVelocity();
        telemetry.addLine(handoffStatus);
        telemetry.addData("x, y", "%.1f, %.1f", pose.x(), pose.y());
        telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("aiming at", aimTop ? "TOP hive" : "BOTTOM hive");
        telemetry.addData("turret angle (deg)", "%.1f  pos %.3f %s", errorDeg, turretPos,
                turretAtLimit ? "** AT LIMIT - turn the robot (hold CIRCLE) **" : "LOCKED");
        telemetry.addData("Shooter speed", (vL + vR) / 2.0);
        telemetry.addData("Shooter L / R", "%.0f / %.0f", vL, vR);
        telemetry.addData("Flywheel target (D-pad U/D)", "%.0f", targetVelocity);
        telemetry.update();

        log.row(pose.x(), pose.y(), Math.toDegrees(pose.heading()), errorDeg, vL, vR, (vL + vR) / 2.0,
                atSpeed, r2, feeding, transferLeft.getPower(),
                hardwareMap.voltageSensor.iterator().next().getVoltage(), targetVelocity,
                shooterLeft.getPower(), shooterRight.getPower(), errorDeg, turretPos);
    }

    // BANG-BANG: slower than the target = full power, at or above the target = no power (the wheel coasts).
    private void bangBang(double ticksPerSecond) {
        if (shooterLeft.getVelocity() < ticksPerSecond) shooterLeft.setPower(1.0);
        else shooterLeft.setPower(0);

        if (shooterRight.getVelocity() < ticksPerSecond) shooterRight.setPower(1.0);
        else shooterRight.setPower(0);
    }

    private double shooterSpeed() {
        return (shooterLeft.getVelocity() + shooterRight.getVelocity()) / 2.0;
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