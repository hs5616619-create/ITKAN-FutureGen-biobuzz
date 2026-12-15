package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * AUTON SHOOT TEST 2: the robot does NOT drive. Put it at the shooting spot, load 4 balls, press a button.
 * Every test starts like auton: flywheel from a stop, shoot, flywheel off.
 *
 *   CROSS    = A: PULSES       wait for speed, open + push for FEED_MS, close. 4 times. (what HamzaSTShootingChanges does)
 *   CIRCLE   = B: TIMED        no speed check at all: spin for SPIN_MS, open, push for DUMP_MS, close.
 *   SQUARE   = C: GATED STREAM stopper opens ONCE and stays open. The transfer only pushes while the flywheel
 *                              is at speed, and stops by itself each time a ball slows the flywheel down.
 *   TRIANGLE = D: CLEAR PULSES like A, but the stopper is fully open BEFORE the ball moves, and the next ball
 *                              is pulled back off the stopper BEFORE it closes. 4 times.
 *   R2       = E: ALL AT ONCE  wait for speed, open, push all the balls for DUMP_MS without stopping, close.
 *                              Bang-bang goes to full power by itself as each ball slows the flywheel.
 *
 *   OPTIONS  = F: ALWAYS ON    the transfer never stops, even during spin-up. Only the stopper opens and
 *                              closes: wait for speed, open for FEED_MS, close. 4 times.
 *
 * All 6 tests use bang-bang unless you switch with R1.
 *
 *   R1                 = flywheel control: BANG-BANG <-> SET VELOCITY (run the same test both ways)
 *   D-pad UP / DOWN    = flywheel target +/- 25
 *   D-pad RIGHT / LEFT = FEED_MS +/- 10 (tests A and D)
 *   Hold L2            = intake (to load balls), hold L1 = transfer backwards
 *
 * For each test write down: how many balls SCORED, and how many came out on each opening.
 * Run each test at least 5 times. One good run means nothing.
 * Logs every loop to the "shoottest2" csv (see CsvLog).
 */
@TeleOp(name = "AutonShootTest2", group = "Test")
public class AutonShootTest2 extends LinearOpMode {

    // ---- flywheel ----
    private double target = 1450;                      // ticks per second. D-pad UP/DOWN
    private static final double READY_BELOW = 20;      // "at speed" = between target - 20 ...
    private static final double READY_ABOVE = 50;      // ... and target + 50 ...
    private static final double STEADY_MS = 100;       // ... for this long in a row
    private static final double READY_TIMEOUT_MS = 3000;   // give up waiting and shoot anyway

    // ---- transfer ----
    private static final double FEED_POWER = -0.8;     // pushes a ball into the flywheel
    private static final double STAGE_POWER = -0.15;   // test A: gentle push that moves the next ball up
    private static final double STAGE_MS = 250;
    private static final double MIN_CLOSED_MS = 500;   // tests A and D: stopper stays closed at least this long
    private double feedMs = 100;                       // tests A and D: one push. D-pad LEFT/RIGHT

    // ---- tests B and E ----
    private static final double SPIN_MS = 2500;        // spin up this long, then shoot no matter what
    private static final double DUMP_MS = 2000;        // tests B and E: push all the balls for this long

    // ---- test C: gated stream ----
    private static final double STREAM_POWER = -0.5;   // slower than FEED_POWER so the balls arrive one at a time
    private static final double STREAM_MS = 4000;      // total time with the stopper open
    private static final double GATE_BELOW = 20;       // transfer pushes only while speed >= target - 20

    // ---- test D: clear pulses ----
    private static final double OPEN_WAIT_MS = 150;    // time for the stopper servo to finish opening
    private static final double PULLBACK_POWER = 0.3;  // backwards
    private static final double PULLBACK_MS = 80;      // pull the next ball off the stopper before it closes

    // ---- test F: always on ----
    private static final double ALWAYS_POWER = -0.5;   // transfer power for the whole test. Static Auto uses -1.0

    private static final double STOPPER_CLOSED_POS = 0.7;
    private static final double STOPPER_OPEN_POS = 0.0;

    private DcMotor transferLeft, transferRight;
    private DcMotorEx shooterLeft, shooterRight;
    private Servo stopperServo;
    private CsvLog log;

    private boolean bangBang = true;       // R1 switches this
    private boolean flywheelOn = false;
    private final ElapsedTime steadyTimer = new ElapsedTime();

    // results of the last test, shown on the screen
    private String lastTest = "none yet";
    private String openSpeeds = "";
    private String dips = "";
    private int ball = 0;

    @Override
    public void runOpMode() {
        transferLeft  = hardwareMap.get(DcMotor.class, "tl");
        transferRight = hardwareMap.get(DcMotor.class, "tr");
        shooterLeft   = hardwareMap.get(DcMotorEx.class, "sl");
        shooterRight  = hardwareMap.get(DcMotorEx.class, "sr");
        stopperServo  = hardwareMap.get(Servo.class, "ss");
        Servo flower1 = hardwareMap.get(Servo.class, "f1");
        Servo flower2 = hardwareMap.get(Servo.class, "f2");

        shooterLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterRight.setDirection(DcMotorSimple.Direction.REVERSE);
        transferLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        transferRight.setDirection(DcMotorSimple.Direction.FORWARD);
        flower1.setDirection(Servo.Direction.FORWARD);
        flower2.setDirection(Servo.Direction.REVERSE);
        stopperServo.setDirection(Servo.Direction.FORWARD);

        shooterLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transferLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);   // stops the balls right away
        transferRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        setFlywheelMode();

        stopperServo.setPosition(STOPPER_CLOSED_POS);
        flower1.setPosition(1.0);   // flower bar up, same as auton
        flower2.setPosition(1.0);

        log = new CsvLog("shoottest2", "test,ball,bangBang,target,speedL,speedR,speed,stopperPos,transferPower,battery");
        telemetry.addData("Log", log.status);
        telemetry.addLine("Ready. Press START, then a test button.");
        telemetry.update();
        waitForStart();

        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false, lastR1 = false;
        while (opModeIsActive()) {
            if (gamepad1.cross)         testPulses();
            else if (gamepad1.circle)   testTimed();
            else if (gamepad1.square)   testGatedStream();
            else if (gamepad1.triangle) testClearPulses();
            else if (gamepad1.right_trigger > 0.5) testAllAtOnce();
            else if (gamepad1.options)  testAlwaysOn();

            // settings (one step per press)
            if (gamepad1.dpad_up && !lastUp)       target += 25;
            if (gamepad1.dpad_down && !lastDown)   target -= 25;
            if (gamepad1.dpad_right && !lastRight) feedMs += 10;
            if (gamepad1.dpad_left && !lastLeft)   feedMs = Math.max(20, feedMs - 10);
            if (gamepad1.right_bumper && !lastR1) { bangBang = !bangBang; setFlywheelMode(); }
            lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
            lastLeft = gamepad1.dpad_left; lastRight = gamepad1.dpad_right; lastR1 = gamepad1.right_bumper;

            // loading balls between tests
            if (gamepad1.left_trigger > 0.1)  setTransfer(-1.0);
            else if (gamepad1.left_bumper)    setTransfer(1.0);
            else                              setTransfer(0);

            update();
        }
        setTransfer(0);
        flywheelOff();
        log.close();
    }

    // ==========================================
    // THE 6 TESTS
    // ==========================================

    // A: one short push per ball, stopper closed in between.
    private void testPulses() {
        startTest("A: pulses");
        for (ball = 1; ball <= 4 && opModeIsActive(); ball++) {
            waitForSpeed();
            double speedAtOpen = shooterSpeed();

            stopperServo.setPosition(STOPPER_OPEN_POS);
            setTransfer(FEED_POWER);
            double lowest = pause(feedMs);

            setTransfer(0);
            stopperServo.setPosition(STOPPER_CLOSED_POS);

            // gently move the next ball up to the stopper, then stop
            setTransfer(STAGE_POWER);
            lowest = Math.min(lowest, pause(STAGE_MS));
            setTransfer(0);
            lowest = Math.min(lowest, pause(MIN_CLOSED_MS - STAGE_MS));

            record(speedAtOpen, lowest);
        }
        endTest();
    }

    // B: no speed check. Spin for a fixed time, then push everything through.
    private void testTimed() {
        startTest("B: timed");
        ball = 1;
        pause(SPIN_MS);
        double speedAtOpen = shooterSpeed();

        stopperServo.setPosition(STOPPER_OPEN_POS);
        setTransfer(FEED_POWER);
        double lowest = pause(DUMP_MS);

        setTransfer(0);
        stopperServo.setPosition(STOPPER_CLOSED_POS);
        record(speedAtOpen, lowest);
        endTest();
    }

    // C: the stopper opens once and stays open, so it can never catch a ball.
    //    The flywheel speed decides when the transfer pushes.
    private void testGatedStream() {
        startTest("C: gated stream");
        ball = 1;
        waitForSpeed();
        double speedAtOpen = shooterSpeed();

        stopperServo.setPosition(STOPPER_OPEN_POS);
        pause(OPEN_WAIT_MS);

        double lowest = speedAtOpen;
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.milliseconds() < STREAM_MS) {
            if (shooterSpeed() >= target - GATE_BELOW) setTransfer(STREAM_POWER);
            else                                       setTransfer(0);
            lowest = Math.min(lowest, shooterSpeed());
            update();
        }

        setTransfer(0);
        stopperServo.setPosition(STOPPER_CLOSED_POS);
        record(speedAtOpen, lowest);
        endTest();
    }

    // D: like A, but nothing is touching the stopper while it moves.
    private void testClearPulses() {
        startTest("D: clear pulses");
        for (ball = 1; ball <= 4 && opModeIsActive(); ball++) {
            waitForSpeed();
            double speedAtOpen = shooterSpeed();

            // open first, and wait until the stopper is out of the way
            stopperServo.setPosition(STOPPER_OPEN_POS);
            double lowest = pause(OPEN_WAIT_MS);

            // push one ball
            setTransfer(FEED_POWER);
            lowest = Math.min(lowest, pause(feedMs));

            // pull the next ball back so the stopper doesn't close on it
            setTransfer(PULLBACK_POWER);
            lowest = Math.min(lowest, pause(PULLBACK_MS));
            setTransfer(0);

            stopperServo.setPosition(STOPPER_CLOSED_POS);
            lowest = Math.min(lowest, pause(MIN_CLOSED_MS));

            record(speedAtOpen, lowest);
        }
        endTest();
    }

    // E: wait for speed, then push everything through in one go. Like B, but with the speed check.
    private void testAllAtOnce() {
        startTest("E: all at once");
        ball = 1;
        waitForSpeed();
        double speedAtOpen = shooterSpeed();

        stopperServo.setPosition(STOPPER_OPEN_POS);
        setTransfer(FEED_POWER);
        double lowest = pause(DUMP_MS);

        setTransfer(0);
        stopperServo.setPosition(STOPPER_CLOSED_POS);
        record(speedAtOpen, lowest);
        endTest();
    }

    // F: the transfer runs the whole time. Only the stopper moves.
    private void testAlwaysOn() {
        startTest("F: always on");
        setTransfer(ALWAYS_POWER);   // on from the start, pushing the balls against the closed stopper
        for (ball = 1; ball <= 4 && opModeIsActive(); ball++) {
            waitForSpeed();
            double speedAtOpen = shooterSpeed();

            stopperServo.setPosition(STOPPER_OPEN_POS);
            double lowest = pause(feedMs);

            stopperServo.setPosition(STOPPER_CLOSED_POS);
            lowest = Math.min(lowest, pause(MIN_CLOSED_MS));

            record(speedAtOpen, lowest);
        }
        setTransfer(0);
        endTest();
    }

    // ==========================================
    // HELPERS
    // ==========================================

    private void startTest(String name) {
        lastTest = name + (bangBang ? " (bang-bang)" : " (setVelocity)");
        openSpeeds = "";
        dips = "";
        setTransfer(0);
        stopperServo.setPosition(STOPPER_CLOSED_POS);
        flywheelOn = true;
        if (!bangBang) {
            shooterLeft.setVelocity(target);
            shooterRight.setVelocity(target);
        }
    }

    private void endTest() {
        ball = 0;
        flywheelOff();
    }

    private void record(double speedAtOpen, double lowest) {
        openSpeeds += String.format("%.0f ", speedAtOpen);
        dips += String.format("%.0f ", speedAtOpen - lowest);
    }

    // Wait until the speed has stayed in range for STEADY_MS, or READY_TIMEOUT_MS passes.
    private void waitForSpeed() {
        ElapsedTime t = new ElapsedTime();
        steadyTimer.reset();
        while (opModeIsActive() && t.milliseconds() < READY_TIMEOUT_MS) {
            double speed = shooterSpeed();
            if (speed < target - READY_BELOW || speed > target + READY_ABOVE) steadyTimer.reset();
            if (steadyTimer.milliseconds() >= STEADY_MS) return;
            update();
        }
    }

    // Like sleep(), but keeps the flywheel, log and screen running. Returns the lowest speed it saw.
    private double pause(double ms) {
        double lowest = shooterSpeed();
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.milliseconds() < ms) {
            lowest = Math.min(lowest, shooterSpeed());
            update();
        }
        return lowest;
    }

    // Runs every loop, in every test: flywheel control, log, screen.
    private void update() {
        double vL = shooterLeft.getVelocity(), vR = shooterRight.getVelocity();

        // bang-bang: full power below the target, no power above it
        if (flywheelOn && bangBang) {
            shooterLeft.setPower(vL < target ? 1.0 : 0);
            shooterRight.setPower(vR < target ? 1.0 : 0);
        }

        log.row(lastTest, ball, bangBang ? 1 : 0, target, vL, vR, (vL + vR) / 2.0, stopperServo.getPosition(),
                transferLeft.getPower(), hardwareMap.voltageSensor.iterator().next().getVoltage());

        telemetry.addLine("X=A pulses | O=B timed | []=C gated stream | /\\=D clear pulses | R2=E all at once | OPTIONS=F always on");
        telemetry.addData("Flywheel control (R1)", bangBang ? "BANG-BANG" : "SET VELOCITY");
        telemetry.addData("Target (D-pad U/D)", "%.0f", target);
        telemetry.addData("FEED_MS (D-pad L/R)", "%.0f", feedMs);
        telemetry.addData("Speed now", "%.0f", (vL + vR) / 2.0);
        telemetry.addLine();
        telemetry.addData("Last test", lastTest);
        telemetry.addData("Speed at each opening", openSpeeds.isEmpty() ? "-" : openSpeeds);
        telemetry.addData("Dip after each opening", dips.isEmpty() ? "-" : dips);
        telemetry.addLine("Dip: under 30 = nothing came out, 40-80 = one ball, over 90 = two or more");
        telemetry.update();
    }

    private void setFlywheelMode() {
        DcMotor.RunMode mode = bangBang ? DcMotor.RunMode.RUN_WITHOUT_ENCODER : DcMotor.RunMode.RUN_USING_ENCODER;
        shooterLeft.setMode(mode);
        shooterRight.setMode(mode);
    }

    private void flywheelOff() {
        flywheelOn = false;
        shooterLeft.setPower(0);
        shooterRight.setPower(0);
    }

    private void setTransfer(double power) {
        transferLeft.setPower(power);
        transferRight.setPower(power);
    }

    private double shooterSpeed() {
        return (shooterLeft.getVelocity() + shooterRight.getVelocity()) / 2.0;
    }
}
