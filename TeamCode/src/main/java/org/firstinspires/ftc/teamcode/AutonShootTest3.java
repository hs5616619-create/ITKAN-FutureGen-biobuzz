package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * AUTON SHOOT TEST 3: the two best ways of shooting so far, plus 4 new ones that are close to them.
 * The robot does NOT drive. Put it at the shooting spot, load 4 balls, press a button.
 * Every test starts like auton: flywheel from a stop (bang-bang), shoot 4 balls, flywheel off.
 *
 * THE TWO WE ALREADY KNOW
 *   BOTTOM button (cross)   = 1: CLEAR PULSES   test D from AutonShootTest2 (HamzaSTv6 shooting).
 *                                               For each ball: open the stopper, push, pull back, close.
 *   RIGHT button (circle)   = 2: OPEN PUSHES    HamzaSTv6c / v7 shooting. The stopper opens ONCE and stays open.
 *                                               For each ball: push, stop, wait for the flywheel.
 *
 * NEW ONES, CLOSE TO 1
 *   LEFT button (square)    = 3: FAST PULSES    like 1, but the stopper only stays closed 150 ms, not 500.
 *   TOP button (triangle)   = 4: NO PULL-BACK   like 1, but the transfer just stops. It never runs backward.
 *
 * NEW ONES, CLOSE TO 2
 *   R2                      = 5: OPEN + PULL-BACK   like 2, but after each push the transfer pulls the next
 *                                               ball back a little, so it can't roll into the flywheel by itself.
 *   OPTIONS                 = 6: PUSH UNTIL HIT like 2, but the push has no fixed time. The transfer pushes
 *                                               until the flywheel slows down (the ball has hit it), then stops.
 *
 *   R1                 = loop speed: FAST <-> SLOW LIKE AUTON. In a real auton each loop takes about 40 ms,
 *                        here about 10 ms. Slow mode makes this test behave like the auton will.
 *                        Run your favorite test both ways.
 *   D-pad UP / DOWN    = flywheel target +/- 25
 *   D-pad RIGHT / LEFT = FEED_MS +/- 10 (how long one push lasts, tests 1 to 5)
 *   Hold L2            = intake (to load balls), hold L1 = transfer backwards
 *
 * For each test write down: how many balls SCORED, and which ball number missed (1st, 2nd, 3rd, 4th).
 * Run each test at least 5 times. One good run means nothing.
 * Logs every loop to the "shoottest3" csv (see CsvLog).
 */
@TeleOp(name = "AutonShootTest3", group = "Test")
public class AutonShootTest3 extends LinearOpMode {

    // ---- flywheel ----
    private double target = 1450;                      // ticks per second. D-pad UP/DOWN
    private static final double READY_BELOW = 20;      // "at speed" = between target - 20 ...
    private static final double READY_ABOVE = 50;      // ... and target + 50 ...
    private static final double STEADY_MS = 100;       // ... for this long in a row
    private static final double READY_TIMEOUT_MS = 3000;   // give up waiting and shoot anyway

    // ---- one push ----
    private static final double OPEN_WAIT_MS = 150;    // time for the stopper servo to finish opening
    private static final double FEED_POWER = -0.8;     // pushes a ball into the flywheel
    private double feedMs = 100;                       // how long one push lasts. D-pad LEFT/RIGHT
    private static final double PULLBACK_POWER = 0.3;  // backwards
    private static final double PULLBACK_MS = 80;      // how long the pull-back lasts

    // ---- tests 1, 3, 4: the stopper closes after every ball ----
    private static final double MIN_CLOSED_MS = 500;        // tests 1 and 4: stopper stays closed at least this long
    private static final double FAST_MIN_CLOSED_MS = 150;   // test 3

    // ---- tests 2, 5, 6: the stopper stays open ----
    private static final double AFTER_PUSH_MS = 150;   // after a push, wait this long before checking the speed,
                                                       // so the ball has time to reach the flywheel

    // ---- test 6: push until hit ----
    private static final double HIT_DROP = 30;         // "the ball hit" = speed is this far below the target...
    private static final int HIT_LOOPS = 2;            // ...for this many loops in a row (one reading can be noise)
    private static final double MAX_PUSH_MS = 400;     // stop pushing after this long even if nothing was felt

    // ---- slow loop ----
    private static final long SLOW_LOOP_EXTRA_MS = 30; // added to every loop in slow mode (10 + 30 = about 40 ms)

    private static final double STOPPER_CLOSED_POS = 0.7;
    private static final double STOPPER_OPEN_POS = 0.0;

    private DcMotor transferLeft, transferRight;
    private DcMotorEx shooterLeft, shooterRight;
    private Servo stopperServo;
    private CsvLog log;

    private boolean slowLoop = false;      // R1 switches this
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
        shooterLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);    // our bang-bang code controls the speed
        shooterRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);   // stops the balls right away
        transferRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        stopperServo.setPosition(STOPPER_CLOSED_POS);
        flower1.setPosition(1.0);   // flower bar up
        flower2.setPosition(1.0);

        log = new CsvLog("shoottest3", "test,ball,slowLoop,target,speedL,speedR,speed,stopperPos,transferPower,battery");
        telemetry.addData("Log", log.status);
        telemetry.addLine("Ready. Press START, then a test button.");
        telemetry.update();
        waitForStart();

        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false, lastR1 = false;
        while (opModeIsActive()) {
            if (gamepad1.cross)         testClearPulses();
            else if (gamepad1.circle)   testOpenPushes();
            else if (gamepad1.square)   testFastPulses();
            else if (gamepad1.triangle) testNoPullback();
            else if (gamepad1.right_trigger > 0.5) testOpenPullback();
            else if (gamepad1.options)  testPushUntilHit();

            // settings (one step per press)
            if (gamepad1.dpad_up && !lastUp)       target += 25;
            if (gamepad1.dpad_down && !lastDown)   target -= 25;
            if (gamepad1.dpad_right && !lastRight) feedMs += 10;
            if (gamepad1.dpad_left && !lastLeft)   feedMs = Math.max(20, feedMs - 10);
            if (gamepad1.right_bumper && !lastR1)  slowLoop = !slowLoop;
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

    // 1: nothing is touching the stopper while it moves. (test D from AutonShootTest2)
    private void testClearPulses() {
        startTest("1: clear pulses");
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

    // 2: the stopper opens once and stays open. One push per ball. (HamzaSTv6c / v7)
    private void testOpenPushes() {
        startTest("2: open pushes");
        waitForSpeed();
        stopperServo.setPosition(STOPPER_OPEN_POS);
        pause(OPEN_WAIT_MS);

        for (ball = 1; ball <= 4 && opModeIsActive(); ball++) {
            waitForSpeed();
            double speedAtPush = shooterSpeed();

            // push one ball, then stop
            setTransfer(FEED_POWER);
            double lowest = pause(feedMs);
            setTransfer(0);

            // give the ball time to reach the flywheel
            lowest = Math.min(lowest, pause(AFTER_PUSH_MS));

            record(speedAtPush, lowest);
        }
        stopperServo.setPosition(STOPPER_CLOSED_POS);
        endTest();
    }

    // 3: like 1, but the stopper only has to stay closed FAST_MIN_CLOSED_MS. (HamzaSTv6b)
    private void testFastPulses() {
        startTest("3: fast pulses");
        for (ball = 1; ball <= 4 && opModeIsActive(); ball++) {
            waitForSpeed();
            double speedAtOpen = shooterSpeed();

            stopperServo.setPosition(STOPPER_OPEN_POS);
            double lowest = pause(OPEN_WAIT_MS);

            setTransfer(FEED_POWER);
            lowest = Math.min(lowest, pause(feedMs));

            setTransfer(PULLBACK_POWER);
            lowest = Math.min(lowest, pause(PULLBACK_MS));
            setTransfer(0);

            stopperServo.setPosition(STOPPER_CLOSED_POS);
            lowest = Math.min(lowest, pause(FAST_MIN_CLOSED_MS));

            record(speedAtOpen, lowest);
        }
        endTest();
    }

    // 4: like 1, but no pull-back. The transfer just stops. (HamzaSTv6a)
    private void testNoPullback() {
        startTest("4: no pull-back");
        for (ball = 1; ball <= 4 && opModeIsActive(); ball++) {
            waitForSpeed();
            double speedAtOpen = shooterSpeed();

            stopperServo.setPosition(STOPPER_OPEN_POS);
            double lowest = pause(OPEN_WAIT_MS);

            setTransfer(FEED_POWER);
            lowest = Math.min(lowest, pause(feedMs));
            setTransfer(0);

            stopperServo.setPosition(STOPPER_CLOSED_POS);
            lowest = Math.min(lowest, pause(MIN_CLOSED_MS));

            record(speedAtOpen, lowest);
        }
        endTest();
    }

    // 5: like 2, but after each push the next ball is pulled back a little.
    private void testOpenPullback() {
        startTest("5: open + pull-back");
        waitForSpeed();
        stopperServo.setPosition(STOPPER_OPEN_POS);
        pause(OPEN_WAIT_MS);

        for (ball = 1; ball <= 4 && opModeIsActive(); ball++) {
            waitForSpeed();
            double speedAtPush = shooterSpeed();

            // push one ball
            setTransfer(FEED_POWER);
            double lowest = pause(feedMs);

            // pull the next ball back, so it can't roll into the flywheel by itself
            setTransfer(PULLBACK_POWER);
            lowest = Math.min(lowest, pause(PULLBACK_MS));
            setTransfer(0);

            lowest = Math.min(lowest, pause(AFTER_PUSH_MS));

            record(speedAtPush, lowest);
        }
        stopperServo.setPosition(STOPPER_CLOSED_POS);
        endTest();
    }

    // 6: like 2, but the push lasts until the flywheel slows down (= the ball has hit it), not a fixed time.
    private void testPushUntilHit() {
        startTest("6: push until hit");
        waitForSpeed();
        stopperServo.setPosition(STOPPER_OPEN_POS);
        pause(OPEN_WAIT_MS);

        for (ball = 1; ball <= 4 && opModeIsActive(); ball++) {
            waitForSpeed();
            double speedAtPush = shooterSpeed();
            double lowest = speedAtPush;

            // push until the speed has been HIT_DROP below the target for HIT_LOOPS loops, or MAX_PUSH_MS passes
            setTransfer(FEED_POWER);
            int lowLoops = 0;
            ElapsedTime t = new ElapsedTime();
            while (opModeIsActive() && lowLoops < HIT_LOOPS && t.milliseconds() < MAX_PUSH_MS) {
                double speed = shooterSpeed();
                if (speed < target - HIT_DROP) lowLoops++;
                else                           lowLoops = 0;
                lowest = Math.min(lowest, speed);
                update();
            }
            setTransfer(0);

            lowest = Math.min(lowest, pause(AFTER_PUSH_MS));

            record(speedAtPush, lowest);
        }
        stopperServo.setPosition(STOPPER_CLOSED_POS);
        endTest();
    }

    // ==========================================
    // HELPERS
    // ==========================================

    private void startTest(String name) {
        lastTest = name + (slowLoop ? " (slow loop)" : " (fast loop)");
        openSpeeds = "";
        dips = "";
        setTransfer(0);
        stopperServo.setPosition(STOPPER_CLOSED_POS);
        flywheelOn = true;
    }

    private void endTest() {
        ball = 0;
        setTransfer(0);
        flywheelOff();
    }

    private void record(double speedBefore, double lowest) {
        openSpeeds += String.format("%.0f ", speedBefore);
        dips += String.format("%.0f ", speedBefore - lowest);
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
        if (flywheelOn) {
            shooterLeft.setPower(vL < target ? 1.0 : 0);
            shooterRight.setPower(vR < target ? 1.0 : 0);
        }

        log.row(lastTest, ball, slowLoop ? 1 : 0, target, vL, vR, (vL + vR) / 2.0, stopperServo.getPosition(),
                transferLeft.getPower(), hardwareMap.voltageSensor.iterator().next().getVoltage());

        telemetry.addLine("BOTTOM=1 clear pulses | RIGHT=2 open pushes | LEFT=3 fast pulses");
        telemetry.addLine("TOP=4 no pull-back | R2=5 open + pull-back | OPTIONS=6 push until hit");
        telemetry.addData("Loop speed (R1)", slowLoop ? "SLOW, LIKE AUTON" : "FAST");
        telemetry.addData("Target (D-pad U/D)", "%.0f", target);
        telemetry.addData("FEED_MS (D-pad L/R)", "%.0f", feedMs);
        telemetry.addData("Speed now", "%.0f", (vL + vR) / 2.0);
        telemetry.addLine();
        telemetry.addData("Last test", lastTest);
        telemetry.addData("Speed before each ball", openSpeeds.isEmpty() ? "-" : openSpeeds);
        telemetry.addData("Dip after each ball", dips.isEmpty() ? "-" : dips);
        telemetry.addLine("Dip: under 30 = nothing came out, 40-80 = one ball, over 90 = two or more");
        telemetry.update();

        // slow mode: make each loop about as long as a real auton loop
        if (slowLoop) sleep(SLOW_LOOP_EXTRA_MS);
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
