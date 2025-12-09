package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

public class ShooterSubsystem {
    DcMotorEx shooterMotorLeft, shooterMotorRight;
    private final int ticksPerRev; // encoder ticks per revolution (set in constructor)
    private double shooterTarget = Teleop_Constants.TARGET_RPM_DEFAULT;

    // proportional-only controller (no I and no D as requested)
    private double kP = 0.00075; // tuned roughly; you may need to adjust
    // simple feedforward: power contribution per RPM of target
    // placeholder: at 3000 RPM -> ~0.75 power (0.00025 * 3000)
    private double kF = 0.000215; // tune this for your shooter

    private boolean running = false;

    // velocity estimator state (encoder is on shooterMotorRight)
    private long lastEncoderPosition;
    private long lastTimeNs;
    private double estimatedTicksPerSecond = 0.0;
    private static final double SMOOTHING_ALPHA = 0.4; // 1.0 = no smoothing, lower = smoother

    // Single-motor constructor (placeholder) - other opmodes can use this when only one motor is present
    public ShooterSubsystem(DcMotorEx shooterMotorLeft, int ticksPerRev) {
        this.shooterMotorLeft = shooterMotorLeft;
        this.shooterMotorRight = null; // no follower motor
        this.ticksPerRev = (ticksPerRev > 0) ? ticksPerRev : 8192;

        // configure left motor as encoder master
        shooterMotorLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotorLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotorLeft.setDirection(DcMotorSimple.Direction.FORWARD);

        // initialize estimator (no right motor in single-motor setup)
        this.lastEncoderPosition = 0;
        this.lastTimeNs = System.nanoTime();
    }

    // Two-motor constructor (master + follower)
    public ShooterSubsystem(DcMotorEx shooterMotorLeft, DcMotorEx shooterMotorRight, int ticksPerRev) {
        this.shooterMotorLeft = shooterMotorLeft;
        this.shooterMotorRight = shooterMotorRight;
        // if caller passed a non-positive ticksPerRev, fall back to a sane default
        this.ticksPerRev = (ticksPerRev > 0) ? ticksPerRev : 8192;

        // configure left motor as encoder master
        shooterMotorLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotorLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotorLeft.setDirection(DcMotorSimple.Direction.FORWARD);

        // configure right motor as follower (no encoder read)
        shooterMotorRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotorRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotorRight.setDirection(DcMotorSimple.Direction.REVERSE);

        // initialize estimator state (encoder is on shooterMotorRight)
        this.lastEncoderPosition = shooterMotorRight.getCurrentPosition();
        this.lastTimeNs = System.nanoTime();

        //shooterMotor.setVelocityPIDFCoefficients(0.4, 0, 0, 12);
        //shooterMotor.setVelocityPIDFCoefficients(0.8, 0, 0, 12);
    }

    public void setShooterTargetRPM(double targetRPM) {
        shooterTarget = targetRPM;
    }

    // non-blocking start: just enable controller
    public void start() {
        running = true;
        // reset estimator to avoid spikes
        if (shooterMotorRight != null) {
            lastEncoderPosition = shooterMotorRight.getCurrentPosition();
            lastTimeNs = System.nanoTime();
            estimatedTicksPerSecond = 0.0;
        }
    }

    // non-blocking stop: stop motors and disable controller
    public void stop() {
        running = false;
        if (shooterMotorLeft != null) shooterMotorLeft.setPower(0);
        if (shooterMotorRight != null) shooterMotorRight.setPower(0);
    }

    // Calculate velocity in ticks per second from encoder position/time differences
    // (encoder is on shooterMotorRight; RUN_WITHOUT_ENCODER means native getVelocity() returns 0)
    public synchronized double getVelocity() {
        if (shooterMotorRight == null) return 0.0;

        long nowNs = System.nanoTime();
        int nowPos = shooterMotorRight.getCurrentPosition();

        if (lastTimeNs == 0) {
            lastTimeNs = nowNs;
            lastEncoderPosition = nowPos;
            return 0.0;
        }

        long dtNs = nowNs - lastTimeNs;
        if (dtNs <= 0) {
            // time did not advance; return previous estimate
            return estimatedTicksPerSecond;
        }

        double dtSec = dtNs / 1e9;
        long deltaTicks = (long) nowPos - lastEncoderPosition;
        double rawTicksPerSecond = deltaTicks / dtSec;

        // exponential smoothing to reduce noise
        estimatedTicksPerSecond = SMOOTHING_ALPHA * rawTicksPerSecond + (1.0 - SMOOTHING_ALPHA) * estimatedTicksPerSecond;

        // update state for next call
        lastEncoderPosition = nowPos;
        lastTimeNs = nowNs;

        return estimatedTicksPerSecond;
    }

    // call this frequently from your OpMode loop (non-blocking)
    public void update() {
        if (!running) return;

        // read current velocity in ticks per second from estimator
        double currentTicksPerSecond = getVelocity();
        double currentRPM = (currentTicksPerSecond / (double) ticksPerRev) * 60.0;

        double error = shooterTarget - currentRPM;

        // feedforward based on target RPM
        double ff = kF * shooterTarget; // power baseline from target

        // proportional control + feedforward
        double power = ff + kP * error;

        // clamp to valid motor power range (NO NEGATIVE POWER to prevent active braking/locking)
        if (power < 0.0) power = 0.0; // prevent reverse/braking that causes locking
        if (power > 1.0) power = 1.0;

        // apply same power to available motors
        if (shooterMotorLeft != null) shooterMotorLeft.setPower(power);
        if (shooterMotorRight != null) shooterMotorRight.setPower(power);
    }

    public double getRPM() {
        double currentTicksPerSecond = getVelocity();
        return (currentTicksPerSecond / (double) ticksPerRev) * 60.0;
    }

    public double getShooterTargetRPM() {
        return shooterTarget;
    }

    // optional: allow tuning kP and kF at runtime
    public void setKP(double kP) { this.kP = kP; }
    public double getKP() { return this.kP; }
    public void setKF(double kF) { this.kF = kF; }
    public double getKF() { return this.kF; }
}