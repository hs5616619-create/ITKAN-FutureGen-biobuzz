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
 * Meet2TeleopV2 = Meet2Teleop + (to do) POSE HANDOFF from auton + (to do) ODOMETRY AUTO-AIM.
 * The code below still works exactly like Meet2Teleop. The TODOs are the plan, in order:
 *   POSE HANDOFF: TODO 1-4   (do these first: auto-aim needs to know where the robot is)
 *   AUTO-AIM:     TODO 5-8
 * Hints + solutions for each TODO: see the "Odometry Auto-Aim" explainer page.
 * Run Meet2AutonV2 (not Meet2Auton) before this: it's the auton that saves the pose.
 */
@TeleOp(name = "IFGT", group = "Teleop")
public class IFGT extends OpMode {

    private static final double TRANSFER_POWER = -0.8;
    private static final double REVERSE_POWER  = 1.0;


    private static final double TARGET_SHOOTER_VELOCITY = 1600.0;

    // Distance-based shooter settings.
// These are starting values, not calibrated test results.
    private static final double[] SHOOTER_DISTANCES = {
            20, 30, 40, 50, 60
    };

    private static final double[] SHOOTER_VELOCITIES = {
            1200, 1300, 1400, 1500, 1600
    };

    private double currentTargetVelocity = TARGET_SHOOTER_VELOCITY;
    private double lastTargetVelocity = TARGET_SHOOTER_VELOCITY;

    // Current velocity target used by the shooter


    private static final double FLOWER_UP_POS   = 1.0;
    private static final double FLOWER_DOWN_POS = 0.6;

    private static final double STOPPER_CLOSED_POS = 0.7;
    private static final double STOPPER_OPEN_POS   = 0.0;
    // how close to the target speed we can shoot at
    private static final double VELOCITY_TOLERANCE = 100;
    // how long it must stay at speed before we shoot
    private static final double STEADY_MS = 150;
    // when the stopper opens, run the transfer backwards this long to free the ball, then feed.
    private static final double BACKOFF_MS    = 150;
    private static final double BACKOFF_POWER = 0.3;   // gentle reverse (REVERSE_POWER direction)
    // after the back-off, feed forward this long = one ball, then the stopper closes no matter what.
    // 2+ balls per shot: lower it. Ball doesn't leave: raise it.
    private static final double FEED_MS = 200;
    // stay closed at least this long between shots (servo needs time to swing back in front of the next ball)
    private static final double MIN_CLOSED_MS = 300;

    private static final boolean SWAP_BACK_MOTORS = false;
    // the Pedro heading that points away from the drivers. use this when auton hands off pose
    // use 180 deg for driver on the left side of field (red parking lot)
    private static final double DRIVER_FORWARD_DEG = 180;

    private static final Pose RESET_POSE = new Pose(9, 9, Math.toRadians(0));

    // TODO 2b (pose handoff): a START_POSE (x, y, heading) for when no auton ran:
    //   the spot + direction you always place the robot at before pressing INIT.
    // TODO 4 (pose handoff): a RESET_POSE: a spot you can drive the robot into (a corner / against a wall)
    //   during the match, to fix drift.
    private static final double FIELD_CENTER = 70;

    private static final Pose RED_BOTTOM = new Pose(58, 57, 0);
    private static final Pose RED_TOP    = new Pose(58, 82, 0);

    private static final Pose BLUE_BOTTOM = new Pose(84, 55, 0);
    private static final Pose BLUE_TOP    = new Pose(84, 81, 0);
    // same as Meet4's Limelight aim (per DEGREE of error)
    private static final double AIM_KP = 0.02, AIM_MIN_TURN = 0.06, AIM_MAX_TURN = 0.8, AIMED_DEG = 1.0;
    // TODO 5 (auto-aim): four target points (x, y), one per basket, and the field center (72, 72)
    //   that splits the field into 4 quadrants. Also AIM_KP, AIM_MIN_TURN, AIM_MAX_TURN, AIMED_DEG
    //   (start with the Limelight values from Meet4Teleop: 0.02 per DEGREE, 0.06, 0.4, 1.0).


    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor transferLeft, transferRight;
    private DcMotorEx shooterLeft, shooterRight;
    private Servo flowerServo1, flowerServo2;
    private Servo stopperServo;
    private GoBildaPinpointDriver pinpoint;   // only its gyro (heading) is used here
    // TODO 1 (pose handoff): replace "pinpoint" with Pedro's localizer, so teleop knows x and y too
    //   (the raw Pinpoint here has no pod settings, so its x/y would be wrong; Pedro's has them).
    private PinpointLocalizer localizer;
    // shown at INIT and during the match: did auton's pose arrive?
    private String handoffStatus = "NO AUTON POSE (redeployed, power cycled, or teleop INIT'd twice?) -> x, y = 0";
    private boolean flowerIsDown = false;


    // timer to track how long the speed has been steady for
    private ElapsedTime steadyTimer = new ElapsedTime();
    // keep track of if the shooter was ready (for the rumble on the controller)
    private boolean wasReady = false;

    // stopper: open/closed state and how long it has been open
    private boolean stopperOpen = false;
    private ElapsedTime stopperTimer = new ElapsedTime();


    double currentVelocity;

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
//        pinpoint     = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        // TODO 1 (pose handoff): create the localizer here instead, using Constants.localizerConfig.
        // TODO 2 (pose handoff): replace the if/else below:
        //   auton ran (PoseHandoff.x is not NaN) -> set the localizer to auton's x, y, heading, then clear PoseHandoff
        //   no auton
        //   -> set it to START_POSE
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


        setFlower(FLOWER_UP_POS);
        stopperServo.setPosition(STOPPER_CLOSED_POS);

        telemetry.addLine(handoffStatus);
        telemetry.addLine("Ready. Press START.");
        telemetry.update();
    }

    @Override
    public void loop() {

        double y  = deadband(gamepad1.left_stick_y);
        double x  = deadband(-gamepad1.left_stick_x);
        double rx = deadband(gamepad1.right_stick_x);

//        pinpoint.update();
//        double heading = pinpoint.getHeading(AngleUnit.RADIANS);
        // TODO 3 (pose handoff): update the localizer and read its pose (x, y, heading).
        //   For field-centric, heading = pose heading - DRIVER_FORWARD_DEG (in radians).
        localizer.update();
        Pose pose = localizer.state().pose();
        double heading = pose.heading() - Math.toRadians(DRIVER_FORWARD_DEG);
        // when you click the share button, the heading will reset
        if (gamepad1.share) localizer.setPose(new Pose(pose.x(), pose.y(), Math.toRadians(DRIVER_FORWARD_DEG)));
        double fieldX = x * Math.cos(-heading) - y * Math.sin(-heading);
        double fieldY = x * Math.sin(-heading) + y * Math.cos(-heading);
        x = fieldX * 1.1;   // strafe correction goes AFTER the rotation (it fixes the robot's sideways motion)
        y = fieldY;

        // TODO 6 (auto-aim): pick the target: which quadrant is the robot in? (x < 72? y < 72?)
        //   -> that quadrant's basket point.
        Pose target;

// Select alliance based on which side of the field the robot is on.
        boolean onRedSide = pose.x() < FIELD_CENTER;

// Your rule: if the robot is on the top half,
// aim at that alliance's bottom basket.
        if (pose.y() >= FIELD_CENTER) {

            target = onRedSide ? RED_BOTTOM : BLUE_BOTTOM;

        } else {

            target = onRedSide ? RED_TOP : BLUE_TOP;
        }
        // TODO 7 (auto-aim): angle from the robot to the target (Math.atan2), minus the robot's heading,
        //   wrapped to -180..180. While R2 or CIRCLE is held, replace rx with a turn toward it.
        //   aimed = |error| < AIMED_DEG.

        double angleToTarget = Math.atan2(target.y() - pose.y(), target.x() - pose.x());
        double errorDeg = Math.toDegrees(AngleUnit.normalizeRadians(angleToTarget - pose.heading()));
        boolean aimed = Math.abs(errorDeg) < AIMED_DEG;

        // Distance from the robot to the selected basket
        double distanceToBasket = Math.hypot(
                target.x() - pose.x(),
                target.y() - pose.y()
        );

// Only use distance-based power while auto-aim is active
        if (gamepad1.circle) {
            currentTargetVelocity = getShooterVelocityForDistance(distanceToBasket);
        } else {
            currentTargetVelocity = TARGET_SHOOTER_VELOCITY;
        }

// Reset the steady timer whenever the requested speed changes.
        if (Math.abs(currentTargetVelocity - lastTargetVelocity) > 1) {
            steadyTimer.reset();
            lastTargetVelocity = currentTargetVelocity;
        }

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
        // Holding R2 shoots one ball per pulse: open -> back off -> feed FEED_MS -> close.
        // It reopens only after MIN_CLOSED_MS AND once the flywheel is steady at speed again.
        // (Waiting for the speed dip alone let all 4 through: the dip shows up too late.)
        if (gamepad1.right_bumper) {
            setShooterPower(-1.0);
        } else {
            setShooterVelocity(currentTargetVelocity);
        }

        boolean ready = !gamepad1.right_bumper && shooterReady();   // checked every loop so the steady timer stays accurate
        boolean r2 = gamepad1.right_trigger > 0.1;
        if (stopperOpen) {
            if (!r2 || stopperTimer.milliseconds() >= BACKOFF_MS + FEED_MS) {
                stopperOpen = false;          // pulse over (or R2 released): close
                stopperTimer.reset();         // now times how long it has been closed
                steadyTimer.reset();          // must be steady at speed again before the next ball
            }
            // TODO 8 (auto-aim): only open when aimed too:  r2 && ready && aimed && ...
        } else if (r2 && ready && aimed
        && stopperTimer.milliseconds() >= MIN_CLOSED_MS) {
            stopperOpen = true;               // start a pulse
            stopperTimer.reset();             // now times the back-off + feed
        }
        stopperServo.setPosition(stopperOpen ? STOPPER_OPEN_POS : STOPPER_CLOSED_POS);
        boolean backingOff = stopperOpen && stopperTimer.milliseconds() < BACKOFF_MS;



        // L1 = reverse; while the stopper is opening, back the ball off it; then feed (R2 or L2).
        if (gamepad1.left_bumper) {
            setTransfer(REVERSE_POWER);
        } else if (backingOff) {
            setTransfer(BACKOFF_POWER);
        } else if (gamepad1.left_trigger > 0.1 || stopperOpen) {
            setTransfer(TRANSFER_POWER);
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
        telemetry.addData("Shooter speed", shooterSpeed());
        telemetry.addData("Shooter L Vel", shooterLeft.getVelocity());
        telemetry.addData("Shooter R Vel", shooterRight.getVelocity());
        telemetry.addData("Basket Distance", "%.1f inches", distanceToBasket);
        telemetry.addData("Target Shooter Velocity", "%.0f", currentTargetVelocity);
        telemetry.addData("Shooter Ready", ready);
        telemetry.update();
    }



    private void setShooterVelocity(double ticksPerSecond) {
        shooterLeft.setVelocity(ticksPerSecond);
        shooterRight.setVelocity(ticksPerSecond);
    }

    // calculates shooter speed
    private double shooterSpeed() {
        return (shooterLeft.getVelocity() + shooterRight.getVelocity()) / 2.0;
    }

    // This function returns true once the speed has stayed close to the target for STEADY_MS.
    private boolean shooterReady() {

        double leftError = Math.abs(
                shooterLeft.getVelocity() - currentTargetVelocity
        );

        double rightError = Math.abs(
                shooterRight.getVelocity() - currentTargetVelocity
        );

        if (leftError > VELOCITY_TOLERANCE ||
                rightError > VELOCITY_TOLERANCE) {

            steadyTimer.reset();
        }

        return steadyTimer.milliseconds() >= STEADY_MS;
    }

    private double getShooterVelocityForDistance(double distance) {

        // Use the lowest setting for distances below the table
        if (distance <= SHOOTER_DISTANCES[0]) {
            return SHOOTER_VELOCITIES[0];
        }

        // Use the highest setting for distances above the table
        int last = SHOOTER_DISTANCES.length - 1;

        if (distance >= SHOOTER_DISTANCES[last]) {
            return SHOOTER_VELOCITIES[last];
        }

        // Find the two calibration points surrounding the distance
        for (int i = 0; i < last; i++) {

            if (distance >= SHOOTER_DISTANCES[i]
                    && distance <= SHOOTER_DISTANCES[i + 1]) {

                double distance1 = SHOOTER_DISTANCES[i];
                double distance2 = SHOOTER_DISTANCES[i + 1];

                double velocity1 = SHOOTER_VELOCITIES[i];
                double velocity2 = SHOOTER_VELOCITIES[i + 1];

                // Smoothly calculate the required velocity
                double ratio = (distance - distance1) / (distance2 - distance1);

                return velocity1 + ratio * (velocity2 - velocity1);
            }
        }

        return TARGET_SHOOTER_VELOCITY;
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
        backRight.setPower(0);}
}
