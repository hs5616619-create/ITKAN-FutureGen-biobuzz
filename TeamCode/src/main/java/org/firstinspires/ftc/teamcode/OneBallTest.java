package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayList;

/*
 * ONE BALL TEST: does every ball fly the same way when the flywheel is at the same speed?
 * The robot does NOT drive. Put it at the shooting spot and don't move it between shots.
 *
 *   1. Press R1 to turn the flywheel on. It stays on (bang-bang) until you press R1 again.
 *   2. Press the BOTTOM button (cross / A). The robot waits until the flywheel is at speed, however long
 *      that takes, and then shoots ONE ball, the same way test D and HamzaSTv2c do.
 *   3. Watch the ball, then press where it went:
 *        LEFT button  (square)   = SHORT
 *        RIGHT button (circle)   = GOOD
 *        TOP button   (triangle) = LONG
 *   4. Repeat. The screen lists every shot: flywheel speed when it fired, how far the speed dipped, where it went.
 *
 *   D-pad UP / DOWN    = flywheel target +/- 25
 *   D-pad RIGHT / LEFT = FEED_MS +/- 10
 *   Hold L2            = intake (to load balls), hold L1 = transfer backwards
 *
 * If the speeds are all the same but the balls land in different places, the flywheel is not the problem
 * (look at the balls, the hood, or how the ball meets the wheel).
 * Logs every loop to the "oneball" csv (see CsvLog).
 */
@TeleOp(name = "OneBallTest", group = "Test")
public class OneBallTest extends LinearOpMode {

    // ---- flywheel ----
    private double target = 1450;                      // ticks per second. D-pad UP/DOWN
    private static final double READY_BELOW = 20;      // "at speed" = between target - 20 ...
    private static final double READY_ABOVE = 50;      // ... and target + 50 ...
    private static final double STEADY_MS = 100;       // ... for this long in a row

    // ---- one shot (same numbers as test D and HamzaSTv2c) ----
    private static final double OPEN_WAIT_MS = 150;    // time for the stopper servo to finish opening
    private static final double FEED_POWER = -0.8;     // pushes a ball into the flywheel
    private double feedMs = 100;                       // how long the push lasts. D-pad LEFT/RIGHT
    private static final double PULLBACK_POWER = 0.3;  // backwards
    private static final double PULLBACK_MS = 80;      // pull the next ball off the stopper before it closes
    private static final double MIN_CLOSED_MS = 500;   // keep watching the speed this long after the shot

    private static final double STOPPER_CLOSED_POS = 0.7;
    private static final double STOPPER_OPEN_POS = 0.0;

    private DcMotor transferLeft, transferRight;
    private DcMotorEx shooterLeft, shooterRight;
    private Servo stopperServo;
    private CsvLog log;

    private boolean flywheelOn = false;
    private String state = "idle";

    // one line per shot, shown on the screen
    private final ArrayList<String> shots = new ArrayList<>();
    private String result = "";   // where the last ball went: SHORT, GOOD or LONG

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
        flower1.setPosition(1.0);   // flower bar up, same as auton
        flower2.setPosition(1.0);

        log = new CsvLog("oneball", "shot,result,state,target,speedL,speedR,speed,stopperPos,transferPower,battery");
        telemetry.addData("Log", log.status);
        telemetry.addLine("Ready. Press START, then R1 for the flywheel.");
        telemetry.update();
        waitForStart();

        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false, lastR1 = false;
        while (opModeIsActive()) {
            if (gamepad1.cross) shootOne();

            // where did the last ball go?
            if (gamepad1.square)        mark("SHORT");
            else if (gamepad1.circle)   mark("GOOD");
            else if (gamepad1.triangle) mark("LONG");

            // settings (one step per press)
            if (gamepad1.right_bumper && !lastR1) setFlywheel(!flywheelOn);
            if (gamepad1.dpad_up && !lastUp)       target += 25;
            if (gamepad1.dpad_down && !lastDown)   target -= 25;
            if (gamepad1.dpad_right && !lastRight) feedMs += 10;
            if (gamepad1.dpad_left && !lastLeft)   feedMs = Math.max(20, feedMs - 10);
            lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
            lastLeft = gamepad1.dpad_left; lastRight = gamepad1.dpad_right; lastR1 = gamepad1.right_bumper;

            // loading balls between shots
            if (gamepad1.left_trigger > 0.1)  setTransfer(-1.0);
            else if (gamepad1.left_bumper)    setTransfer(1.0);
            else                              setTransfer(0);

            update();
        }
        setTransfer(0);
        setFlywheel(false);
        log.close();
    }

    // Waits for the flywheel, then shoots ONE ball.
    private void shootOne() {
        setTransfer(0);
        setFlywheel(true);
        result = "";

        // wait until the speed has stayed in range for STEADY_MS. No time limit.
        state = "waiting for speed";
        ElapsedTime steady = new ElapsedTime();
        while (opModeIsActive() && steady.milliseconds() < STEADY_MS) {
            double speed = shooterSpeed();
            if (speed < target - READY_BELOW || speed > target + READY_ABOVE) steady.reset();
            update();
        }
        double speedAtOpen = shooterSpeed();

        // open first, and wait until the stopper is out of the way
        state = "shooting";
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

        shots.add(String.format("#%d  target %.0f  speed %.0f  dip %.0f", shots.size() + 1, target, speedAtOpen, speedAtOpen - lowest));
        state = "idle";
    }

    // Writes where the last ball went next to that shot.
    private void mark(String where) {
        if (shots.isEmpty() || where.equals(result)) return;
        int last = shots.size() - 1;
        shots.set(last, shots.get(last).split("  ->")[0] + "  -> " + where);
        result = where;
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

    // Runs every loop: flywheel control, log, screen.
    private void update() {
        double vL = shooterLeft.getVelocity(), vR = shooterRight.getVelocity();

        // bang-bang: full power below the target, no power above it
        if (flywheelOn) {
            shooterLeft.setPower(vL < target ? 1.0 : 0);
            shooterRight.setPower(vR < target ? 1.0 : 0);
        }

        log.row(shots.size(), result, state, target, vL, vR, (vL + vR) / 2.0, stopperServo.getPosition(),
                transferLeft.getPower(), hardwareMap.voltageSensor.iterator().next().getVoltage());

        telemetry.addLine("R1 = flywheel | BOTTOM button = shoot one");
        telemetry.addLine("after the shot:  LEFT = short | RIGHT = good | TOP = long");
        telemetry.addData("Flywheel (R1)", flywheelOn ? "ON" : "off");
        telemetry.addData("Target (D-pad U/D)", "%.0f", target);
        telemetry.addData("FEED_MS (D-pad L/R)", "%.0f", feedMs);
        telemetry.addData("Speed now", "%.0f", (vL + vR) / 2.0);
        telemetry.addData("Doing", state);
        telemetry.addLine();
        // newest shot first, so the last one is always on the screen
        for (int i = shots.size() - 1; i >= 0 && i >= shots.size() - 12; i--) telemetry.addLine(shots.get(i));
        telemetry.update();
    }

    private void setFlywheel(boolean on) {
        flywheelOn = on;
        if (!on) {
            shooterLeft.setPower(0);
            shooterRight.setPower(0);
        }
    }

    private void setTransfer(double power) {
        transferLeft.setPower(power);
        transferRight.setPower(power);
    }

    private double shooterSpeed() {
        return (shooterLeft.getVelocity() + shooterRight.getVelocity()) / 2.0;
    }
}
