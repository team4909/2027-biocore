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
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.vision.VisionConstants;

public final class DriveToTag extends Command {
    //How far away to end from the tag
    //MPS is meters per second
    private static final double STANDOFF_METERS = 1.0;
    private static final double MAX_SPEED_MPS = 0.2; // capped at 20 cm per second
    private static final double MAX_ACCEL_MPS2 = 0.2; //how quicklu the along line speed changes
    private static final double POSITION_TOLERANCE_METERS = 0.05; // how far away it can be from goal before its considered arrived
    private static final double HEADING_TOLERANCE_RAD = Math.toRadians(3.0); // how far away it can face before its considered the right heading
    private static final double CROSS_TRACK_KP = 1.0; // How strongly the robot steers sidaways back toward the line
    private static final double HEADING_KP = 4.0; // Controls how strongly toward the final heading
    private static final double MAX_TURN_RATE_RAD_PER_SEC = Math.PI; // caps rotation at pi radians per second

    private final CommandSwerveDrivetrain drivetrain;
    private final int targetTagId;
    private final SlewRateLimiter alongLineSpeed = new SlewRateLimiter(MAX_ACCEL_MPS2);
    private final SwerveRequest.ApplyRobotSpeeds driveRequest =
            new SwerveRequest.ApplyRobotSpeeds().withDriveRequestType(DriveRequestType.Velocity);

    private Pose2d goal;
    private Translation2d lineDirection;

    private DriveToTag(CommandSwerveDrivetrain drivetrain, int targetTagId) {
        this.drivetrain = drivetrain;
        this.targetTagId = targetTagId;
        addRequirements(drivetrain);
        setName("DriveToTag" + targetTagId);
    }

    public static Command create(CommandSwerveDrivetrain drivetrain, int targetTagId) {
        return new DriveToTag(drivetrain, targetTagId);
    }

    @Override
    public void initialize() {
        alongLineSpeed.reset(0.0);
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

        // As the remaining distance shrinks, reduce speed so the robot can stop.
        double brakingSpeed = Math.sqrt(2.0 * MAX_ACCEL_MPS2 * Math.abs(alongError));
        double requestedSpeed = Math.copySign(Math.min(MAX_SPEED_MPS, brakingSpeed), alongError);
        Translation2d fieldVelocity = lineDirection.times(alongLineSpeed.calculate(requestedSpeed))
                .plus(sidewaysError.times(CROSS_TRACK_KP));
        double speed = fieldVelocity.getNorm();
        if (speed > MAX_SPEED_MPS) {
            fieldVelocity = fieldVelocity.times(MAX_SPEED_MPS / speed);
        }

        double headingError = goal.getRotation().minus(current.getRotation()).getRadians();
        double turnRate = MathUtil.clamp(
                HEADING_KP * headingError, -MAX_TURN_RATE_RAD_PER_SEC, MAX_TURN_RATE_RAD_PER_SEC);
        if (toGoal.getNorm() <= POSITION_TOLERANCE_METERS) {
            fieldVelocity = new Translation2d();
        }

        drivetrain.setControl(driveRequest.withSpeeds(ChassisSpeeds.fromFieldRelativeSpeeds(
                fieldVelocity.getX(), fieldVelocity.getY(), turnRate, current.getRotation())));
    }

    @Override
    public boolean isFinished() {
        if (goal == null) {
            return true;
        }

        Pose2d current = drivetrain.getState().Pose;
        return current.getTranslation().getDistance(goal.getTranslation()) <= POSITION_TOLERANCE_METERS
                && Math.abs(goal.getRotation().minus(current.getRotation()).getRadians())
                        <= HEADING_TOLERANCE_RAD;
    }

    @Override
    public void end(boolean interrupted) {
        drivetrain.setControl(driveRequest.withSpeeds(new ChassisSpeeds()));
    }
}