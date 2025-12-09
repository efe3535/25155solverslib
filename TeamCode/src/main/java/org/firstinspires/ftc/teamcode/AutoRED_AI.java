package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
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

import java.util.List;
import java.util.function.Supplier;

@Configurable
@Autonomous
public class AutoRED_AI extends CommandOpMode {
    private Follower follower;
    private Timer opmodeTimer;
    private TelemetryData telemetryData;

    public static Pose startingPose_REDGOAL = new Pose(122.161, 124.890, Math.toRadians(37));
    public static Pose startingPose_CENTER = new Pose(72.08561236623068, 11.814506539833536, Math.toRadians(90));
    public static Pose startingPose = startingPose_REDGOAL;

    private PathChain Path1, Path2, Path3, Path4, Path5;

    private DcMotor intakeMotor;
    private DcMotorEx shooterMotorLeft, shooterMotorRight;
    private ShooterSubsystem shooter;
    private Limelight3A limelight;

    private boolean valid = false;
    private double aprilTagX = 0, id;
    private int ticksPerRev = 8192;

    @Override
    public void initialize() {
        super.reset();

        opmodeTimer = new Timer();
        telemetryData = new TelemetryData(telemetry);

        // Initialize hardware
        initHardware();

        // Initialize follower
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startingPose);
        follower.update();

        // Build all paths
        buildPaths();

        // Schedule the autonomous sequence
        schedule(
                // Continuous follower and shooter update - runs in background throughout entire auto
                new RunCommand(() -> {
                    follower.update();
                    shooter.update();
                }).perpetually(),

                // First cycle: shoot preload
                goAndShootCommand(() -> follower.getPose()),

                // Navigate to first sample pickup
                new FollowPathCommand(follower, Path1, true),

                // First sample pickup
                startIntakeCommand(),
                new FollowPathCommand(follower, Path2, true),
                stopIntakeCommand(),

                // Return and shoot
                new FollowPathCommand(follower, Path3, true),
                goAndShootCommand(() -> follower.getPose()),

                // Second sample cycle
                createReturnPath(new Pose(101, 60)),
                startIntakeCommand(),
                new FollowPathCommand(follower, Path4, true),
                stopIntakeCommand(),
                goAndShootCommand(() -> follower.getPose()),

                // Third sample cycle
                createReturnPath(new Pose(101, 36)),
                startIntakeCommand(),
                new FollowPathCommand(follower, Path5, true),
                stopIntakeCommand(),
                goAndShootCommand(() -> follower.getPose()),

                // Cleanup
                new InstantCommand(() -> {
                    shooter.stop();
                    intakeMotor.setPower(0);
                })
        );
    }

    private void initHardware() {
        intakeMotor = hardwareMap.dcMotor.get("intake");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        shooterMotorLeft = hardwareMap.get(DcMotorEx.class, "shooterLeft");
        shooterMotorRight = hardwareMap.get(DcMotorEx.class, "shooterRight");
        shooter = new ShooterSubsystem(shooterMotorLeft, shooterMotorRight, ticksPerRev);

        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        limelight.setPollRateHz(100);
        limelight.start();
        limelight.pipelineSwitch(0);
    }

    private void buildPaths() {
        Path1 = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(96.000, 96.000), new Pose(101.000, 84.000)))
                .setLinearHeadingInterpolation(Math.toRadians(37), Math.toRadians(0))
                .build();

        Path2 = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(101.000, 84.000), new Pose(122.000, 84.000)))
                .setTangentHeadingInterpolation()
                .build();

        Path3 = follower.pathBuilder()
                .addPath(new BezierCurve(
                        new Pose(122.000, 84.000),
                        new Pose(119.261, 72.341),
                        new Pose(130.000, 75.000)))
                .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))
                .build();

        Path4 = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(101.000, 60.000), new Pose(122.000, 60.000)))
                .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))
                .build();

        Path5 = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(101.000, 36.000), new Pose(122.000, 36.000)))
                .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))
                .build();
    }

    private InstantCommand goAndShootCommand(Supplier<Pose> startPoseSupplier) {
        return new InstantCommand(() -> {
            Pose start = startPoseSupplier.get();

            // Build shoot path (constructed at command runtime)
            PathChain shootPath = follower.pathBuilder()
                    .addPath(new BezierLine(start, new Pose(96, 96)))
                    .setLinearHeadingInterpolation(start.getHeading(), Math.toRadians(45))
                    .build();

            // Start shooter
            shooter.setShooterTargetRPM(4000);
            shooter.start();

            // Schedule a command-based path follow for the shoot path
            schedule(new FollowPathCommand(follower, shootPath, true, 0.8));

            // Wait briefly to allow the path command to start and the follower to update while the
            // global RunCommand continues calling follower.update(); then poll Limelight.
            // We use a small WaitCommand so this is command-based (scheduled immediately).
            schedule(new WaitCommand(50));

            // Poll Limelight for AprilTag (this blocks briefly while RunCommand keeps running)
            pollLimelight();

            // If AprilTag detected, schedule a TurnToCommand to adjust heading (command-based)
            if (valid) {
                // Use relative turn based on the AprilTag X offset
                double turnAngle = Math.toRadians(aprilTagX);
                // Schedule a TurnCommand (relative turn). Use radians.
                schedule(new TurnCommand(follower, Math.abs(turnAngle), turnAngle < 0));
            }

            // Wait for shooter speed (only blocking wait we keep)
            waitForShooterSpeed();

            // Command-based delay before next action (schedule a WaitCommand and block until it finishes)
            // We'll use a short busy-wait here while RunCommand runs; to keep simple we sleep a bit.
            // Replace with command-based wait scheduled for the opmode main loop.
            schedule(new WaitCommand(1000));

            valid = false;
        });
    }

    private void pollLimelight() {
        long llStart = opmodeTimer.getElapsedTime();
        LLResult result = null;

        while (opmodeTimer.getElapsedTime() - llStart < 300) {
            result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
                for (LLResultTypes.FiducialResult fiducial : fiducials) {
                    id = fiducial.getFiducialId();
                    if (id == 24) {
                        valid = true;
                        aprilTagX = fiducial.getTargetXDegrees();
                        return;
                    }
                }
            }
            sleep(5);
        }
    }

    private void adjustHeadingToAprilTag() {
        // This method is no longer used; heading adjustments are scheduled as TurnToCommand in goAndShootCommand
    }

    private void waitForShooterSpeed() {
        while (shooter.getRPM() < shooter.getShooterTargetRPM() * 0.9) {
            shooter.update();
            sleep(3);
        }
    }

    private InstantCommand startIntakeCommand() {
        return new InstantCommand(() -> intakeMotor.setPower(1));
    }

    private InstantCommand stopIntakeCommand() {
        return new InstantCommand(() -> intakeMotor.setPower(0));
    }

    private FollowPathCommand createReturnPath(Pose targetPose) {
        // Create a return path from the follower's current pose to the given target and
        // return a command-based path follower. This will be constructed at initialize time;
        // the follower's pose used here is the pose at the time this method is called.
        PathChain returnPath = follower.pathBuilder()
                .addPath(new BezierLine(follower.getPose(), targetPose))
                .setLinearHeadingInterpolation(follower.getHeading(), Math.toRadians(0))
                .build();
        return new FollowPathCommand(follower, returnPath, true);
    }

    @Override
    public void run() {
        opmodeTimer.resetTimer();
        super.run();

        telemetryData.addData("X", follower.getPose().getX());
        telemetryData.addData("Y", follower.getPose().getY());
        telemetryData.addData("Heading", Math.toDegrees(follower.getPose().getHeading()));
        telemetryData.addData("Valid AprilTag", valid);
        telemetryData.addData("Shooter RPM", shooter.getRPM());
        telemetryData.update();
    }
}
