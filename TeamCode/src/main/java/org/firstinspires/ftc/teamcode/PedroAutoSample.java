package org.firstinspires.ftc.teamcode;

import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import com.seattlesolvers.solverslib.pedroCommand.TurnCommand;
import com.seattlesolvers.solverslib.util.TelemetryData;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous
public class PedroAutoSample extends CommandOpMode {
    private Follower follower;
    TelemetryData telemetryData = new TelemetryData(telemetry);

    // Poses
    public static Pose startingPose_REDGOAL = new Pose(122.161, 124.890, Math.toRadians(37)); //See ExampleAuto to understand how to use this

    public PathChain Path1, Path2, Path3, Path4, Path5, shoot1;
    public PathChain aprilTagFix;

    public PathChain returnPath;
    private Timer opmodeTimer = null;
    private Servo holderServo = null;
    private Servo feederLeft = null;
    private Servo feederRight = null;
    private DistanceSensor rev2m = null;


    private boolean valid;
    private double aprilTagX = 0, aprilTagY = 0, id;


    private int ticksPerRev = 8192; // 28 / gear_ratio

    private DcMotor intakeMotor;
    private DcMotorEx shooterMotorLeft, shooterMotorRight;
    private ShooterSubsystem shooter;

    private Limelight3A limelight = null;


    public void buildPaths() {
        Path1 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(96.000, 96.000), new Pose(101.000, 84.000))
                )
                .setLinearHeadingInterpolation(Math.toRadians(37), Math.toRadians(0))
                .build();

        Path2 = follower // 1. sıra top alma
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(101.000, 84.000), new Pose(122.000, 84.000))
                )
                .setTangentHeadingInterpolation()
                .build();

        Path3 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(122.000, 84.000),
                                new Pose(119.261, 72.341),
                                new Pose(130.000, 75.000)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))
                .build();
        Path4 = follower // 2. sıra top alma
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(101.000, 60.000), new Pose(122.000, 60.000))
                )
                .setLinearHeadingInterpolation(Math.toRadians(0),Math.toRadians(0))
                .build();

        Path5 = follower // 3. sıra top alma
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(101.000, 36.000), new Pose(122.000, 36.000))
                )
                .setLinearHeadingInterpolation(Math.toRadians(0),Math.toRadians(0))
                .build();



    }

    public InstantCommand goAndShoot(Pose start) {
        shoot1 = follower.pathBuilder().addPath(
                        // Path 1
                        new BezierLine(start, new Pose(96, 96))
                )
                .setLinearHeadingInterpolation(start.getHeading(), Math.toRadians(45)).build();

        shooter.setShooterTargetRPM(3000);
        shooter.start();
        follower.followPath(shoot1,0.8, true);

        while (follower.isBusy() && opModeIsActive()) {
            follower.update();
            shooter.update();
        }

        waitForSpeed();
        delayMs(1000);
        valid = false;
        return new InstantCommand(() -> {
            new TurnCommand(follower,0,true);
        });
    }

    public void waitForSpeed() {
        while (opModeIsActive() && shooter.getRPM() < shooter.getShooterTargetRPM() * 0.9) {
            // wait for shooter to reach speed
            shooter.update();
            sleep(3);
        }
    }

    public void delayMs(int ms) {
        long startTime = opmodeTimer.getElapsedTime();
        while (opModeIsActive() && opmodeTimer.getElapsedTime() - startTime < ms) {
            // wait for delay
            shooter.update();
            sleep(1);
        }
        sleep(1);

    }

    private void initComponents() {
        opmodeTimer = new Timer();
        intakeMotor = hardwareMap.dcMotor.get("intake");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        shooterMotorLeft = hardwareMap.get(DcMotorEx.class, "shooterLeft");
        shooterMotorRight = hardwareMap.get(DcMotorEx.class, "shooterRight");
        shooter = new ShooterSubsystem(shooterMotorLeft, shooterMotorRight, ticksPerRev);
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        holderServo = hardwareMap.get(Servo.class, "holderServo");
        // try to read feeder servos (optional)
        feederLeft = hardwareMap.get(Servo.class, "feederLeft");
        feederRight = hardwareMap.get(Servo.class, "feederRight");
        rev2m = hardwareMap.get(DistanceSensor.class, "distance");


        opmodeTimer.resetTimer();
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startingPose_REDGOAL);
        follower.update();
        limelight.setPollRateHz(100);
        limelight.start();
        limelight.pipelineSwitch(0);
    }


    private InstantCommand grabSample() {
        return new InstantCommand(() -> {
            // Example: intakeSubsystem.grabSample();
        });
    }

    private InstantCommand scoreSample() {
        return new InstantCommand(() -> {
            // Example: outtakeSubsystem.scoreSample();
        });
    }


    @Override
    public void initialize() {
        super.reset();
        opmodeTimer = new Timer();
        // Initialize follower
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startingPose_REDGOAL);
        buildPaths();
        initComponents();

        // Schedule the autonomous sequence
        schedule(
                /*
                new RunCommand(() -> follower.update()),
                // Score preload
                new FollowPathCommand(follower, scorePreload),
                new WaitCommand(1000), // Wait 1 second

                // First pickup cycle
                new FollowPathCommand(follower, grabPickup1).setGlobalMaxPower(0.5), // Sets globalMaxPower to 50% for all future paths
                // (unless a custom maxPower is given)
                grabSample(),
                new FollowPathCommand(follower, scorePickup1),
                scoreSample(),

                // Second pickup cycle
                new FollowPathCommand(follower, grabPickup2),
                grabSample(),
                new FollowPathCommand(follower, scorePickup2, 1.0), // Overrides maxPower to 100% for this path only
                scoreSample(),

                // Third pickup cycle
                new FollowPathCommand(follower, grabPickup3),
                grabSample(),
                new FollowPathCommand(follower, scorePickup3),
                scoreSample(),

                // Park
                new FollowPathCommand(follower, park, false) // park with holdEnd false
                */
                new RunCommand(() -> follower.update())

        );
    }

    @Override
    public void run() {
        opmodeTimer.resetTimer();
        super.run();

        telemetryData.addData("X", follower.getPose().getX());
        telemetryData.addData("Y", follower.getPose().getY());
        telemetryData.addData("Heading", follower.getPose().getHeading());
        telemetryData.update();
    }
}