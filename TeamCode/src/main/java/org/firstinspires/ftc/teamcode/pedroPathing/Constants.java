package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.control.FilteredPIDFCoefficients;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    /*
    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(8.88)
            .forwardZeroPowerAcceleration(-28.4661)
            .lateralZeroPowerAcceleration(-45.0065)
            .translationalPIDFCoefficients(new PIDFCoefficients(0.12,0,0.01,0.025)) // p 0.07 d 0.01 f 0.06
            .headingPIDFCoefficients(new PIDFCoefficients(0.8,0,0.02,0.045)) // p 0.8 d   f 0.045
            //.headingPIDFCoefficients(new PIDFCoefficients(1,0,0.01,0.045)) // p 0.8 d   f 0.045
            .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.010,0.0001,0.000005,0.6,0.015))
            .centripetalScaling(0.00055);
*/
    /* 5 ARALIK
    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(12.188)
            .forwardZeroPowerAcceleration(-22.6292)
            .lateralZeroPowerAcceleration(-48.0138)
            .translationalPIDFCoefficients(new PIDFCoefficients(0.13,0,0.01,0.04)) // p 0.07 d 0.01 f 0.06
            .headingPIDFCoefficients(new PIDFCoefficients(0.8,0,0.02,0.045)) // p 0.8 d   f 0.045
            //.headingPIDFCoefficients(new PIDFCoefficients(1.3,0,0.02,0.046)) // p 0.8 d   f 0.045
            //.headingPIDFCoefficients(new PIDFCoefficients(1,0,0.01,0.045)) // p 0.8 d   f 0.045
            .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.015,0.0001,0.000005,0.6,0.016))
            .centripetalScaling(0.00055);

     */



    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(10.368)
            .forwardZeroPowerAcceleration(-24.9704)
            .lateralZeroPowerAcceleration(-50.4623)
            .translationalPIDFCoefficients(new PIDFCoefficients(0.1,0.0001,0.01,0.025)) // p 0.07 d 0.01 f 0.06
            .headingPIDFCoefficients(new PIDFCoefficients(0.7,0,0.02,0.04)) // p 0.8 d   f 0.045
            //.headingPIDFCoefficients(new PIDFCoefficients(1.3,0,0.02,0.046)) // p 0.8 d   f 0.045
            //.headingPIDFCoefficients(new PIDFCoefficients(1,0,0.01,0.045)) // p 0.8 d   f 0.045
            .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.015,0.0001,0.000005,0.6,0.016))
            .centripetalScaling(0.00055);

    public static PinpointConstants localizerConstants = new PinpointConstants()
            .forwardPodY(-167.82)
            .strafePodX(-60.635)
            .distanceUnit(DistanceUnit.MM)
            .hardwareMapName("pinpoint")
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD);
    /*
    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            .leftRearMotorName("lr")
            .leftFrontMotorName("lf")
            .rightRearMotorName("rr")
            .rightFrontMotorName("rf")
            .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightRearMotorDirection(DcMotorSimple.Direction.FORWARD)
            .xVelocity(86.5380)
            .yVelocity(70.7894);

 */
    /* 5 ARALIK

public static MecanumConstants driveConstants = new MecanumConstants()
        .maxPower(1)
        .leftRearMotorName("lr")
        .leftFrontMotorName("lf")
        .rightRearMotorName("rr")
        .rightFrontMotorName("rf")
        .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
        .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
        .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
        .rightRearMotorDirection(DcMotorSimple.Direction.FORWARD)
        .xVelocity(76.6089)
        .yVelocity(65.4896);
     */

    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            .leftRearMotorName("lr")
            .leftFrontMotorName("lf")
            .rightRearMotorName("rr")
            .rightFrontMotorName("rf")
            .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightRearMotorDirection(DcMotorSimple.Direction.FORWARD)
            .xVelocity(81.9412)
            .yVelocity(67.5756);

    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1, 1);
    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .pinpointLocalizer(localizerConstants)
                .build();
    }
}
