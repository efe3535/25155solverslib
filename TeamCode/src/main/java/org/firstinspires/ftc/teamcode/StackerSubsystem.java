/*package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

public class StackerSubsystem {
    DcMotor stackerLeftMotor;
    DcMotor stackerRightMotor;
    Servo holderServo;
    private double REAR_STACKER_SPEED = 0.8, FRONT_STACKER_SPEED = 0.8;

    public StackerSubsystem(DcMotor stackerLeftMotor,DcMotor stackerRightMotor,Servo holderServo) {
        this.stackerLeftMotor = stackerLeftMotor;
        this.stackerRightMotor = stackerRightMotor;
        this.holderServo = holderServo;
        stackerLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        stackerRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        stackerLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        stackerRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        holderServo.setDirection(Servo.Direction.FORWARD);
    }

    public void pull() {
        stackerLeftMotor.setPower(FRONT_STACKER_SPEED);
        stackerRightMotor.setPower(REAR_STACKER_SPEED);
    }
    public void repell() {
        stackerLeftMotor.setPower(-FRONT_STACKER_SPEED);
        stackerRightMotor.setPower(-REAR_STACKER_SPEED);
    }

    public void hold() {
        holderServo.setPosition(0);
    }

    public void feed() {
        holderServo.setPosition(0.05);
    }

    public void stop() {
        stackerLeftMotor.setPower(0);
        stackerRightMotor.setPower(0);
    }


}
*/

package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;



public class StackerSubsystem {
    DcMotor stackerLeftMotor;
    DcMotor stackerRightMotor;
    // now: two feeder servos that push the ball (like pinball)
    private Servo feederLeftServo;
    private Servo feederRightServo;
    // single holder servo that blocks/lets balls into the shooter
    private Servo holderServo;

    // Feeder servo positions and holder positions
    public static double TUNING_FEEDER_STOP_POS = 0; // neutral/stop position for feeder servos
    public static double TUNING_FEEDER_PUSH_POS = 0.4; // pushing position for feeders

    public static double TUNING_HOLDER_CLOSED_POS = 0.0; // blocks ball
    public static double TUNING_HOLDER_OPEN_POS = 0.05; // allows ball into shooter

    // Encoder-based rotation control
    public static double TUNING_TICKS_PER_ROTATION = 384.5; // Ticks per motor revolution (adjust for your motor)
    public static double TUNING_ROTATION_SPEED = 0.8; // Speed for encoder-based movement
    // ---------------------------------------------------------------------------------------

    private final double REAR_STACKER_SPEED = 0.8;
    private final double FRONT_STACKER_SPEED = 0.8;

    // Cache for distance reading to minimize sensor calls
    private double cachedDistance = -1;
    private long lastDistanceReadTime = 0;
    private static final long DISTANCE_CACHE_MS = 2; // Cache distance reading for 2ms

    // debounce for artifact detection / stable readings
    private boolean lastRawPresence = false;
    private boolean debouncedPresence = false;
    private boolean lastDebouncedPresence = false; // to detect falling edge
    private long lastChangeTimestamp = 0; // millis

    // legacy constructor: stacker motors + single holder (no feeders)
    public StackerSubsystem(DcMotor stackerLeftMotor, DcMotor stackerRightMotor, Servo holderServo) {
        this(stackerLeftMotor, stackerRightMotor, null, null, holderServo);
    }

    // new constructor: stacker motors + two feeder servos + one holder servo
    public StackerSubsystem(DcMotor stackerLeftMotor, DcMotor stackerRightMotor,
                            Servo feederLeftServo, Servo feederRightServo, Servo holderServo) {
        this.stackerLeftMotor = stackerLeftMotor;
        this.stackerRightMotor = stackerRightMotor;
        this.feederLeftServo = feederLeftServo;
        this.feederRightServo = feederRightServo;
        this.holderServo = holderServo;

        stackerLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        stackerRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        stackerLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        stackerRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        if (feederLeftServo != null) feederLeftServo.setDirection(Servo.Direction.FORWARD);
        if (feederRightServo != null) feederRightServo.setDirection(Servo.Direction.FORWARD);
        if (holderServo != null) holderServo.setDirection(Servo.Direction.FORWARD);

        // ensure holder closed and feeders stopped on init
        if (feederLeftServo != null || feederRightServo != null) stopFeed();
        if (holderServo != null) hold();
    }

    // run stacker to pull ball up
    public void pull() {
        stackerLeftMotor.setPower(FRONT_STACKER_SPEED);
        stackerRightMotor.setPower(REAR_STACKER_SPEED);
    }

    // reverse stacker
    public void repell() {
        stackerLeftMotor.setPower(-FRONT_STACKER_SPEED);
        stackerRightMotor.setPower(-REAR_STACKER_SPEED);
    }

    // holder: close (block) and open (allow)
    public void hold() {
        if (holderServo != null) holderServo.setPosition(TUNING_HOLDER_CLOSED_POS);
    }

    public void openHolder() {
        if (holderServo != null) holderServo.setPosition(TUNING_HOLDER_OPEN_POS);
    }

    // feeders: start a pushing motion (set to push position)
    public void feed() {
        if (feederLeftServo != null) feederLeftServo.setPosition(TUNING_FEEDER_STOP_POS);
        if (feederRightServo != null) feederRightServo.setPosition(TUNING_FEEDER_PUSH_POS);
    }

    // stop feeder servos (return to neutral)
    public void stopFeed() {
        if (feederLeftServo != null) feederLeftServo.setPosition(TUNING_FEEDER_PUSH_POS);
        if (feederRightServo != null) feederRightServo.setPosition(TUNING_FEEDER_STOP_POS);
    }

    // stop stacker motors
    public void stop() {
        stackerLeftMotor.setPower(0);
        stackerRightMotor.setPower(0);
    }

    // ==================== ENCODER-BASED ROTATION CONTROL ====================

    /**
     * Runs the stacker motors for a specified number of rotations using encoders.
     * This method is blocking and will wait until the target is reached.
     *
     * @param rotations Number of rotations (positive = pull, negative = repell)
     */
    public void runByRotations(double rotations) {
        runByRotations(rotations, TUNING_ROTATION_SPEED);
    }

    /**
     * Runs the stacker motors for a specified number of rotations at a custom speed.
     * This method is blocking and will wait until the target is reached.
     *
     * @param rotations Number of rotations (positive = pull, negative = repell)
     * @param speed Speed (0.0 to 1.0)
     */
    public void runByRotations(double rotations, double speed) {
        int ticks = (int)(rotations * TUNING_TICKS_PER_ROTATION);

        // Set target positions
        int leftTarget = stackerLeftMotor.getCurrentPosition() + ticks;
        int rightTarget = stackerRightMotor.getCurrentPosition() + ticks;

        stackerLeftMotor.setTargetPosition(leftTarget);
        stackerRightMotor.setTargetPosition(rightTarget);

        // Switch to RUN_TO_POSITION mode
        stackerLeftMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        stackerRightMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        // Set power (direction handled by RUN_TO_POSITION)
        stackerLeftMotor.setPower(Math.abs(speed));
        stackerRightMotor.setPower(Math.abs(speed));

        // Wait until both motors reach target
        while (stackerLeftMotor.isBusy() || stackerRightMotor.isBusy()) {
            // Busy waiting - in OpMode you might want to add telemetry here
            Thread.yield();
        }

        // Stop motors
        stackerLeftMotor.setPower(0);
        stackerRightMotor.setPower(0);

        // Return to RUN_WITHOUT_ENCODER mode for normal operation
        stackerLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        stackerRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /**
     * Starts running the stacker motors for a specified number of rotations (non-blocking).
     * You must call isRotationComplete() to check if movement is done, then call stopRotation().
     *
     * @param rotations Number of rotations (positive = pull, negative = repell)
     */
    public void startRunByRotations(double rotations) {
        startRunByRotations(rotations, TUNING_ROTATION_SPEED);
    }

    /**
     * Starts running the stacker motors for a specified number of rotations at custom speed (non-blocking).
     *
     * @param rotations Number of rotations (positive = pull, negative = repell)
     * @param speed Speed (0.0 to 1.0)
     */
    public void startRunByRotations(double rotations, double speed) {
        int ticks = (int)(rotations * TUNING_TICKS_PER_ROTATION);

        // Set target positions
        int leftTarget = stackerLeftMotor.getCurrentPosition() + ticks;
        int rightTarget = stackerRightMotor.getCurrentPosition() + ticks;

        stackerLeftMotor.setTargetPosition(leftTarget);
        stackerRightMotor.setTargetPosition(rightTarget);

        // Switch to RUN_TO_POSITION mode
        stackerLeftMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        stackerRightMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        // Set power
        stackerLeftMotor.setPower(Math.abs(speed));
        stackerRightMotor.setPower(Math.abs(speed));
    }

    /**
     * Check if the rotation-based movement is complete.
     * @return true if both motors have reached their target
     */
    public boolean isRotationComplete() {
        return !stackerLeftMotor.isBusy() && !stackerRightMotor.isBusy();
    }

    /**
     * Stops rotation-based movement and returns motors to normal mode.
     */
    public void stopRotation() {
        stackerLeftMotor.setPower(0);
        stackerRightMotor.setPower(0);
        stackerLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        stackerRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /**
     * Resets encoder positions to zero.
     */
    public void resetEncoders() {
        stackerLeftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        stackerRightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        stackerLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        stackerRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /**
     * Gets current position of left motor in rotations.
     */
    public double getLeftMotorRotations() {
        return stackerLeftMotor.getCurrentPosition() / TUNING_TICKS_PER_ROTATION;
    }

    /**
     * Gets current position of right motor in rotations.
     */
    public double getRightMotorRotations() {
        return stackerRightMotor.getCurrentPosition() / TUNING_TICKS_PER_ROTATION;
    }
}
