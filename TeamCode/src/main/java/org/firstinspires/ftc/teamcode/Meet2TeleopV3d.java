package org.firstinspires.ftc.teamcode;


import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;


/*
 * Meet2TeleopV3d = Meet2TeleopV3c with NO back-off (BACKOFF_MS = 0) and NO staging (stagePower starts at 0).
 *   Holding R2: wait for flywheel speed -> open stopper -> feed feedMs -> close -> cooldown. Nothing else.
 *   If the stopper sticks with a ball pressed against it, set BACKOFF_MS back to 150.
 * Meet2TeleopV3c = Meet2TeleopV3b + LIVE TUNING from the controller (values on telemetry + in the log):
 *     D-pad UP/DOWN    = flywheel speed +/-25
 *     D-pad RIGHT/LEFT = FEED_MS +/-10
 *     SQUARE           = cycle STAGE_POWER: 0 -> -0.1 -> -0.2 -> -0.3 -> 0
 *   Pre-tuned guesses: speed 1500, feed 70 ms, stage -0.15. Copy the values that work back into the code.
 * Meet2TeleopV3b = Meet2TeleopV3 + transfer BRAKE + 1 s cooldown (MIN_CLOSED_MS) + fire only at 1570-1650
 *                 + gentle staging push between shots (STAGE_POWER)
 *                  + CSV logging to /sdcard/FIRST/logs (compare against Meet2TeleopV3a = control).
 * Meet2TeleopV2 = Meet2Teleop + (to do) POSE HANDOFF from auton + (to do) ODOMETRY AUTO-AIM.
 * Run Meet2AutonV2 (not Meet2Auton) before this: it's the auton that saves the pose.
 */
@TeleOp(name = "Meet2TeleopV3d", group = "Teleop")
public class Meet2TeleopV3d extends OpMode {

    private static final double TRANSFER_POWER = -0.8;
    private static final double REVERSE_POWER  = 1.0;


    private double targetVelocity = 1500.0; // Ticks per second. LIVE TUNE: D-pad UP/DOWN +/-25


    private static final double FLOWER_UP_POS   = 1.0;
    private static final double FLOWER_DOWN_POS = 0.6;

    private static final double STOPPER_CLOSED_POS = 0.7;
    private static final double STOPPER_OPEN_POS   = 0.0;
    // shoot only once the flywheel is at least this close BELOW target (above target is fine).
    // Was +/-100, which let balls 2-3 go out at ~1500 while the flywheel was still recovering.
    private static final double READY_BELOW = 30;
    // ...and no more than this ABOVE target. Overshooting flywheel (logs: one shot at 1790) = long shot. Fires 1570-1650.
    private static final double READY_ABOVE = 50;
    // while R2 is held and the stopper is closed, push the next ball gently up to the stopper so it's ready.
    // Without this the last ball crept forward a little each shot and took ~6 tries (8 s) to go out.
    // TUNE: ball pushes past the CLOSED stopper = lower it; 0 = off (old behavior).
    // LIVE TUNE: SQUARE cycles 0 / -0.1 / -0.2 / -0.3. Pre-tuned lighter than V3b (-0.3 packed balls -> 2 per shot).
    private double stagePower = 0;      // V3d: no staging (SQUARE still cycles it; same direction as TRANSFER_POWER)
    // how long it must stay at speed before we shoot
    private static final double STEADY_MS = 150;
    // when the stopper opens, run the transfer backwards this long to free the ball, then feed.
    private static final double BACKOFF_MS    = 0;     // V3d: no back-off (V3c: 150)
    private static final double BACKOFF_POWER = 0.3;   // gentle reverse (REVERSE_POWER direction)
    // after the back-off, feed forward this long = one ball, then the stopper closes no matter what.
    // 2+ balls per shot: lower it. Ball doesn't leave: raise it.
    // LIVE TUNE: D-pad RIGHT/LEFT = +/-10 ms (shown on telemetry). Copy the good value back here.
    private double feedMs = 100;  // V3d: back to the V3b value; tune with D-pad L/R
    private boolean lastDpadUp, lastDpadDown, lastDpadLeft, lastDpadRight, lastSquare;
    // cooldown: stay closed at least this long between shots (stopper swings back + flywheel recovers).
    // ponytail: fixed wait instead of smarter tracking. Faster shooting: lower it. Weak 2nd/3rd shot: raise it.
    private static final double MIN_CLOSED_MS = 1000;

    private static final boolean SWAP_BACK_MOTORS = false;
    // the Pedro heading that points away from the drivers. use this when auton hands off pose
    // use 180 deg for driver on the left side of field (red parking lot)
    private static final double DRIVER_FORWARD_DEG = 180;

    private static final Pose RESET_POSE = new Pose(9, 9, Math.toRadians(0));

    // TODO 2b (pose handoff): a START_POSE (x, y, heading) for when no auton ran:
    //   the spot + direction you always place the robot at before pressing INIT.
    // TODO 4 (pose handoff): a RESET_POSE: a spot you can drive the robot into (a corner / against a wall)
    //   during the match, to fix drift.
    private static final double FIELD_CENTER = 72;
    // TUNE on a real field: the point inside each basket to aim at
    private static final Pose BASKET_BOTTOM_LEFT  = new Pose(66, 66, 0);
    private static final Pose BASKET_BOTTOM_RIGHT = new Pose(78, 66, 0);
    private static final Pose BASKET_TOP_LEFT     = new Pose(66, 78, 0);
    private static final Pose BASKET_TOP_RIGHT    = new Pose(78, 78, 0);
    // same as Meet4's Limelight aim (per DEGREE of error)
    private static final double AIM_KP = 0.02, AIM_MIN_TURN = 0.06, AIM_MAX_TURN = 0.8, AIMED_DEG = 1.0;

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor transferLeft, transferRight;
    private DcMotorEx shooterLeft, shooterRight;
    private Servo flowerServo1, flowerServo2;
    private Servo stopperServo;
    private PinpointLocalizer localizer;
    // shown at INIT and during the match: did auton's pose arrive?
    private String handoffStatus = "NO AUTON POSE (redeployed, power cycled, or teleop INIT'd twice?) -> x, y = 0";
    private boolean flowerIsDown = false;


    // timer to track how long the speed has been steady for
    private ElapsedTime steadyTimer = new ElapsedTime();
    // keep track of if the shooter was ready (for the rumble on the controller)
    private boolean wasReady = false;

    // a shot in progress, and how long since it started (see the shot timeline in loop())
    private boolean shooting = false;
    private final ElapsedTime shotTimer = new ElapsedTime();


    double currentVelocity;

    private CsvLog log;
    private double lastShotSpeed = 0;   // flywheel speed the moment the last shot started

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
            // no auton: the way the robot faces now = forward (away from the drivers).
            // x, y are unknown (0, 0) until you drive into the corner and press SHARE, so don't trust the aim before that.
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

        // BRAKE so the transfer stops dead when a feed ends; FLOAT keeps coasting and pushes a 2nd ball past the closing stopper
        transferLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        setFlower(FLOWER_UP_POS);
        stopperServo.setPosition(STOPPER_CLOSED_POS);

        telemetry.addLine(handoffStatus);
        log = new CsvLog("teleop_v3d", "x,y,headingDeg,aimErrDeg,speedL,speedR,speed,ready,r2,shooting,shotStarted,shotMs,stopperUp,transferPower,battery,feedMs,stagePower,target");
        telemetry.addData("Log", log.status);
        telemetry.addLine("Ready. Press START.");
        telemetry.update();
    }

    @Override
    public void loop() {

        double y  = deadband(gamepad1.left_stick_y);
        double x  = deadband(-gamepad1.left_stick_x);
        double rx = deadband(gamepad1.right_stick_x);

        localizer.update();
        Pose pose = localizer.state().pose();
        double heading = pose.heading() - Math.toRadians(DRIVER_FORWARD_DEG);
        // when you click the share button, the heading will reset
        if (gamepad1.share) localizer.setPose(new Pose(pose.x(), pose.y(), Math.toRadians(DRIVER_FORWARD_DEG)));
        double fieldX = x * Math.cos(-heading) - y * Math.sin(-heading);
        double fieldY = x * Math.sin(-heading) + y * Math.cos(-heading);
        x = fieldX * 1.1;   // strafe correction goes AFTER the rotation (it fixes the robot's sideways motion)
        y = fieldY;

        Pose target;
        if(pose.x()< FIELD_CENTER){
            if (pose.y() < FIELD_CENTER) {
                target = BASKET_BOTTOM_LEFT;
            }else {
                target = BASKET_TOP_LEFT;
            }

            } else {
                if (pose.y() < FIELD_CENTER){
                    target = BASKET_BOTTOM_RIGHT;
                }else{
                    target = BASKET_TOP_RIGHT;
                }
            }

        double angleToTarget = Math.atan2(target.y() - pose.y(), target.x() - pose.x());
        double errorDeg = Math.toDegrees(AngleUnit.normalizeRadians(angleToTarget - pose.heading()));
        boolean aimed = Math.abs(errorDeg) < AIMED_DEG;
        if (gamepad1.circle) {
            // AIM_KP controls how hard the robot turns for each degree it's off target
            double turn = AIM_KP * errorDeg + Math.copySign(AIM_MIN_TURN, errorDeg);
            rx = aimed ? 0 : -Math.max(-AIM_MAX_TURN, Math.min(AIM_MAX_TURN, turn));
        }

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        frontLeft.setPower((y + x + rx) / denominator);
        backLeft.setPower((y - x + rx) / denominator);
        frontRight.setPower((y - x - rx) / denominator);
        backRight.setPower((y + x - rx) / denominator);

        // Flywheel always spins at target (R1 = reverse to clear a jam).
        if (gamepad1.right_bumper) {
            setShooterPower(-1.0);
        } else {
            setShooterVelocity(targetVelocity);
        }
        // live tuning (one step per press)
        if (gamepad1.dpad_right && !lastDpadRight) feedMs += 10;
        if (gamepad1.dpad_left  && !lastDpadLeft)  feedMs = Math.max(20, feedMs - 10);
        if (gamepad1.dpad_up    && !lastDpadUp)    targetVelocity += 25;
        if (gamepad1.dpad_down  && !lastDpadDown)  targetVelocity -= 25;
        if (gamepad1.square     && !lastSquare)    stagePower = stagePower <= -0.29 ? 0 : Math.round((stagePower - 0.1) * 10) / 10.0;
        lastSquare = gamepad1.square;
        lastDpadRight = gamepad1.dpad_right; lastDpadLeft = gamepad1.dpad_left;
        lastDpadUp = gamepad1.dpad_up; lastDpadDown = gamepad1.dpad_down;

        boolean ready = !gamepad1.right_bumper && shooterReady();   // checked every loop so the steady timer stays accurate
        boolean r2 = gamepad1.right_trigger > 0.1;

        // One shot is one timeline, timed from when it starts:
        //   0 -> BACKOFF_MS              stopper open, transfer backs the ball off the stopper
        //   -> + FEED_MS                 stopper open, transfer feeds one ball
        //   -> + MIN_CLOSED_MS           stopper closed, flywheel recovers
        // Holding R2 starts the next shot once that's over AND the flywheel is steady again.
        // Letting go of R2 mid-shot finishes that one ball (no half-fed ball left at the stopper).
        double t = shotTimer.milliseconds();
        boolean backingOff = shooting && t < BACKOFF_MS;
        boolean feeding    = shooting && t >= BACKOFF_MS && t < BACKOFF_MS + feedMs;
        boolean stopperUp  = backingOff || feeding;
        if (stopperUp) steadyTimer.reset();   // a ball is going through: not "steady" until it's gone
        if (shooting && t >= BACKOFF_MS + feedMs + MIN_CLOSED_MS) shooting = false;   // shot over


        boolean shotStarted = false;
        if (!shooting && r2 && ready) {
            shooting = true;
            shotTimer.reset();
            lastShotSpeed = shooterSpeed();
            shotStarted = true;
        }
        stopperServo.setPosition(stopperUp ? STOPPER_OPEN_POS : STOPPER_CLOSED_POS);

        // L1 = reverse; during a shot: back off, then feed; L2 = intake.
        if (gamepad1.left_bumper) {
            setTransfer(REVERSE_POWER);
        } else if (backingOff) {
            setTransfer(BACKOFF_POWER);
        } else if (feeding || gamepad1.left_trigger > 0.1) {
            setTransfer(TRANSFER_POWER);
        } else if (r2) {
            setTransfer(stagePower);   // stopper closed: line up the next ball
        } else {
            setTransfer(0);
        }


        if (gamepad1.cross) {
            flowerIsDown = true;
        } else if (gamepad1.triangle) {
            flowerIsDown = false;
        }
        setFlower(flowerIsDown ? FLOWER_DOWN_POS : FLOWER_UP_POS);


        // driver feedback: rumble once when the shooter becomes ready; show READY on telemetry
        if (ready && !wasReady) {
            gamepad1.rumble(200);   // one short buzz the moment it's ready
        }


        wasReady = ready;


        String quadrant = (pose.y() < FIELD_CENTER ? "BOTTOM" : "TOP") + "-" + (pose.x() < FIELD_CENTER ? "LEFT" : "RIGHT");
        telemetry.addLine(handoffStatus);
        telemetry.addData("x, y", "%.1f, %.1f", pose.x(), pose.y());
        telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("quadrant", quadrant);
        telemetry.addData("aim error (deg)", "%.1f %s", errorDeg, aimed ? "AIMED" : "");
        double vL = shooterLeft.getVelocity(), vR = shooterRight.getVelocity();
        telemetry.addData("Shooter speed", (vL + vR) / 2.0);
        telemetry.addData("Shooter L Vel", vL);
        telemetry.addData("Shooter R Vel", vR);
        telemetry.addData("Speed at last shot", "%.0f", lastShotSpeed);
        telemetry.addData("FEED_MS (D-pad L/R)", "%.0f", feedMs);
        telemetry.addData("STAGE_POWER (SQUARE)", "%.2f", stagePower);
        telemetry.addData("Flywheel target (D-pad U/D)", "%.0f", targetVelocity);
        telemetry.update();

        log.row(pose.x(), pose.y(), Math.toDegrees(pose.heading()), errorDeg, vL, vR, (vL + vR) / 2.0,
                ready, r2, shooting, shotStarted, t, stopperUp, transferLeft.getPower(),
                hardwareMap.voltageSensor.iterator().next().getVoltage(), feedMs, stagePower, targetVelocity);
    }



    private void setShooterVelocity(double ticksPerSecond) {
        shooterLeft.setVelocity(ticksPerSecond);
        shooterRight.setVelocity(ticksPerSecond);
    }

    // calculates shooter speed
    private double shooterSpeed() {
        return (shooterLeft.getVelocity() + shooterRight.getVelocity()) / 2.0;
    }

    // True once the speed has stayed between target - READY_BELOW and target + READY_ABOVE for STEADY_MS.
    private boolean shooterReady() {
        double speed = shooterSpeed();
        if (speed < targetVelocity - READY_BELOW || speed > targetVelocity + READY_ABOVE) {
            steadyTimer.reset();   // not steady yet: start counting again
        }
        return steadyTimer.milliseconds() >= STEADY_MS;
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
