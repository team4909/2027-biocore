package frc.robot.commands;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.vision.VisionConstants;

public final class DriveToTag extends Command {
    //How far away to end from the tag
    //MPS is meters per second
    private static final double STANDOFF_METERS = 1.0;
    private static final String MAX_SPEED_KEY = "DriveToTag/Max Speed (m/s)";
    private static final double DEFAULT_MAX_SPEED_MPS = 0.8;
    private static final double MIN_SPEED_SETTING_MPS = 0.1;
    private static final double MAX_SPEED_SETTING_MPS = 1.5;
    private static final double MAX_ACCEL_MPS2 = 1.0;
    private static final double STOP_SPEED_MPS = 0.03;
    private static final double POSITION_TOLERANCE_METERS = 0.05; // how far away it can be from goal before its considered arrived
    private static final double HEADING_TOLERANCE_RAD = Math.toRadians(3.0); // how far away it can face before its considered the right heading
    private static final double CROSS_TRACK_KP = 1.0; // How strongly the robot steers sidaways back toward the line
    private static final double ALONG_TRACK_KP = 2.0;
    private static final double HEADING_KP = 4.0; // Controls how strongly toward the final heading
    private static final double MAX_TURN_RATE_RAD_PER_SEC = Math.toRadians(45.0);
    private static final double MAX_TURN_ACCEL_RAD_PER_SEC2 = Math.toRadians(90.0);
    private static final double STOP_TURN_RATE_RAD_PER_SEC = Math.toRadians(5.0);

    private final CommandSwerveDrivetrain drivetrain;
    private final int targetTagId;
    private final SlewRateLimiter turnRateLimiter = new SlewRateLimiter(MAX_TURN_ACCEL_RAD_PER_SEC2);
    private final SwerveRequest.ApplyRobotSpeeds driveRequest =
            new SwerveRequest.ApplyRobotSpeeds().withDriveRequestType(DriveRequestType.Velocity);

    private Pose2d goal;
    private Translation2d lineDirection;
    private Translation2d fieldVelocity;
    private double maxSpeedMps;
    private double lastUpdateSeconds;

    private DriveToTag(CommandSwerveDrivetrain drivetrain, int targetTagId) {
        this.drivetrain = drivetrain;
        this.targetTagId = targetTagId;
        SmartDashboard.setDefaultNumber(MAX_SPEED_KEY, DEFAULT_MAX_SPEED_MPS);
        SmartDashboard.setPersistent(MAX_SPEED_KEY);
        addRequirements(drivetrain);
        setName("DriveToTag" + targetTagId);
    }

    public static Command create(CommandSwerveDrivetrain drivetrain, int targetTagId) {
        return new DriveToTag(drivetrain, targetTagId);
    }

    @Override
    public void initialize() {
        double configuredSpeed = SmartDashboard.getNumber(MAX_SPEED_KEY, DEFAULT_MAX_SPEED_MPS);
        maxSpeedMps = Double.isFinite(configuredSpeed)
                ? MathUtil.clamp(configuredSpeed, MIN_SPEED_SETTING_MPS, MAX_SPEED_SETTING_MPS)
                : DEFAULT_MAX_SPEED_MPS;
        turnRateLimiter.reset(0.0);
        fieldVelocity = new Translation2d();
        lastUpdateSeconds = Timer.getFPGATimestamp();
        goal = null;
        lineDirection = new Translation2d();
        //grabs position of the tag
        var tagPose = VisionConstants.aprilTagLayout.getTagPose(targetTagId);
        if (tagPose.isEmpty()) {
            return;
        }
        //Turn it into a pose2d
        Pose2d tag = tagPose.get().toPose2d();
        Translation2d parkingPosition = tag.transformBy(
                new Transform2d(STANDOFF_METERS, 0.0, Rotation2d.kZero))
                .getTranslation();
        //where we want to be
        goal = new Pose2d(parkingPosition, tag.getTranslation().minus(parkingPosition).getAngle());

        // Capture the line once, using the robot's position when the button is pressed.
        Translation2d startToGoal = parkingPosition.minus(drivetrain.getState().Pose.getTranslation());
        //our distance from goal
        double distance = startToGoal.getNorm();
        
        if (distance > 1e-6) {
            lineDirection = startToGoal.div(distance);
        }
    }

    @Override
    public void execute() {
        if (goal == null) {
            return;
        }

        Pose2d current = drivetrain.getState().Pose;
        Translation2d toGoal = goal.getTranslation().minus(current.getTranslation());

        // Split the remaining distance into along-line and sideways components.
        double alongError = toGoal.getX() * lineDirection.getX()
                + toGoal.getY() * lineDirection.getY();
        Translation2d sidewaysError = toGoal.minus(lineDirection.times(alongError));

        Translation2d requestedVelocity = lineDirection.times(ALONG_TRACK_KP * alongError)
                .plus(sidewaysError.times(CROSS_TRACK_KP));

        // Aim inside the finish tolerance so slowing down still carries us across it.
        double remainingDistance = Math.max(0.0, toGoal.getNorm() - POSITION_TOLERANCE_METERS / 2.0);
        // Leave enough distance to slow down from higher dashboard speed settings.
        double brakingSpeed = Math.sqrt(2.0 * MAX_ACCEL_MPS2 * remainingDistance);
        double speedLimit = Math.min(maxSpeedMps, Math.min(brakingSpeed, ALONG_TRACK_KP * remainingDistance));
        double requestedSpeed = requestedVelocity.getNorm();
        if (requestedSpeed > speedLimit) {
            requestedVelocity = requestedVelocity.times(speedLimit / requestedSpeed);
        }

        double now = Timer.getFPGATimestamp();
        double maxVelocityChange = MAX_ACCEL_MPS2 * (now - lastUpdateSeconds);
        lastUpdateSeconds = now;
        Translation2d velocityChange = requestedVelocity.minus(fieldVelocity);
        double change = velocityChange.getNorm();
        if (change > maxVelocityChange) {
            velocityChange = velocityChange.times(maxVelocityChange / change);
        }
        fieldVelocity = fieldVelocity.plus(velocityChange);

        double headingError = goal.getRotation().minus(current.getRotation()).getRadians();
        double remainingHeadingError = Math.copySign(
                Math.max(0.0, Math.abs(headingError) - HEADING_TOLERANCE_RAD / 2.0), headingError);
        double requestedTurnRate = MathUtil.clamp(
                HEADING_KP * remainingHeadingError, -MAX_TURN_RATE_RAD_PER_SEC, MAX_TURN_RATE_RAD_PER_SEC);
        double turnRate = turnRateLimiter.calculate(requestedTurnRate);

        drivetrain.setControl(driveRequest.withSpeeds(ChassisSpeeds.fromFieldRelativeSpeeds(
                fieldVelocity.getX(), fieldVelocity.getY(), turnRate, current.getRotation())));
    }

    @Override
    public boolean isFinished() {
        if (goal == null) {
            return true;
        }

        var state = drivetrain.getState();
        return state.Pose.getTranslation().getDistance(goal.getTranslation()) <= POSITION_TOLERANCE_METERS
                && Math.abs(goal.getRotation().minus(state.Pose.getRotation()).getRadians())
                        <= HEADING_TOLERANCE_RAD
                && fieldVelocity.getNorm() <= STOP_SPEED_MPS
                && Math.abs(turnRateLimiter.lastValue()) <= STOP_TURN_RATE_RAD_PER_SEC
                && Math.hypot(state.Speeds.vxMetersPerSecond, state.Speeds.vyMetersPerSecond) <= STOP_SPEED_MPS
                && Math.abs(state.Speeds.omegaRadiansPerSecond) <= STOP_TURN_RATE_RAD_PER_SEC;
    }

    @Override
    public void end(boolean interrupted) {
        drivetrain.setControl(driveRequest.withSpeeds(new ChassisSpeeds()));
    }
}
