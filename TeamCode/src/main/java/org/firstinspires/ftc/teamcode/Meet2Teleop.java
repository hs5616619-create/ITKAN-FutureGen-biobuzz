package org.firstinspires.ftc.teamcode;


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



@TeleOp(name = "Meet2Teleop", group = "Teleop")
public class Meet2Teleop extends OpMode {

    private static final double TRANSFER_POWER = -0.8;
    private static final double REVERSE_POWER  = 1.0;


    private static final double TARGET_SHOOTER_VELOCITY = 1600.0; // Ticks per second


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
    // the Pedro heading (degrees) that points AWAY from the drivers. Used only when auton handed
    // over its heading (PoseHandoff). Test: run auton, start this, push forward: robot must go away from you.
    private static final double DRIVER_FORWARD_DEG = 0;


    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor transferLeft, transferRight;
    private DcMotorEx shooterLeft, shooterRight;
    private Servo flowerServo1, flowerServo2;
    private Servo stopperServo;
    private GoBildaPinpointDriver pinpoint;   // only its gyro (heading) is used here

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
        pinpoint     = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        if (Double.isNaN(PoseHandoff.headingRad)) {
            pinpoint.resetPosAndIMU();   // no auton: robot must be still, heading 0 = the way it faces now
        } else {
            // auton just ran: keep its heading so field-centric is right
            pinpoint.setHeading(PoseHandoff.headingRad - Math.toRadians(DRIVER_FORWARD_DEG), AngleUnit.RADIANS);
            PoseHandoff.headingRad = Double.NaN;   // use it once; a second teleop run re-zeroes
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

        telemetry.addLine("Ready. Press START.");
        telemetry.update();
    }

    @Override
    public void loop() {

        double y  = deadband(gamepad1.left_stick_y);
        double x  = deadband(-gamepad1.left_stick_x);
        double rx = deadband(gamepad1.right_stick_x);

        pinpoint.update();
        double heading = pinpoint.getHeading(AngleUnit.RADIANS);
        double fieldX = x * Math.cos(-heading) - y * Math.sin(-heading);
        double fieldY = x * Math.sin(-heading) + y * Math.cos(-heading);
        x = fieldX * 1.1;   // strafe correction goes AFTER the rotation (it fixes the robot's sideways motion)
        y = fieldY;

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
            setShooterVelocity(TARGET_SHOOTER_VELOCITY);
        }
        boolean ready = !gamepad1.right_bumper && shooterReady();   // checked every loop so the steady timer stays accurate
        boolean r2 = gamepad1.right_trigger > 0.1;
        if (stopperOpen) {
            if (!r2 || stopperTimer.milliseconds() >= BACKOFF_MS + FEED_MS) {
                stopperOpen = false;          // pulse over (or R2 released): close
                stopperTimer.reset();         // now times how long it has been closed
                steadyTimer.reset();          // must be steady at speed again before the next ball
            }
        } else if (r2 && ready && stopperTimer.milliseconds() >= MIN_CLOSED_MS) {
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


        telemetry.addData("Shooter speed", shooterSpeed());
        telemetry.addData("Shooter L Vel", shooterLeft.getVelocity());
        telemetry.addData("Shooter R Vel", shooterRight.getVelocity());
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
        double error = Math.abs(shooterSpeed() - TARGET_SHOOTER_VELOCITY);
        if (error > VELOCITY_TOLERANCE) {
            steadyTimer.reset();   // not steady yet: start counting again
        }
        if (steadyTimer.milliseconds() >= STEADY_MS) {
            return true;
        } else {
            return false;
        }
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
