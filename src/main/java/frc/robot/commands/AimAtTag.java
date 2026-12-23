package frc.robot.commands;

import com.ctre.phoenix6.swerve.SwerveRequest;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.command2.Command;

import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Vision.Vision;
import frc.robot.subsystems.Vision.VisionConstants;

import java.util.List;
import java.util.Optional;
import java.util.function.DoubleSupplier;

public class AimAtTag extends Command {



    private final CommandSwerveDrivetrain drivetrain;
    private final Vision vision;
    private final int targetTagId;
    private final double maxAngularVelocity;

    private final DoubleSupplier velocityX;
    private final DoubleSupplier velocityY;

    private final PIDController controller = new PIDController(4.0, 0.0, 0.2);

    private final SwerveRequest.RobotCentric turnRequest =
        new SwerveRequest.RobotCentric();

    public AimAtTag(
        CommandSwerveDrivetrain drivetrain,
        Vision vision,
        int targetTagId,
        double maxAngularVelocity,
        DoubleSupplier velocityX,
        DoubleSupplier velocityY
    ) {
        this.drivetrain = drivetrain;
        this.vision = vision;
        this.targetTagId = targetTagId;
        this.maxAngularVelocity = maxAngularVelocity;
        // Made so robot can still move while aiming
        this.velocityX = velocityX;
        this.velocityY = velocityY;
        
        controller.enableContinuousInput(-Math.PI, Math.PI);

        addRequirements(drivetrain);
    }

    @Override
    public void initialize() {
        controller.reset();
    }

    @Override
    public void execute() {

        // get pose2d of the robot
        var robotPose = drivetrain.getState().Pose;

        
        // get the pose of the tag from the field layout
        var targetTagPose = VisionConstants.aprilTagLayout.getTagPose(targetTagId);
        //Think about: This will never be empty, i dont think
        if (targetTagPose.isEmpty()) {
            //requested omega is requested change, with a number
            //so think of it as "requested to turn at this speed/angle"
            NetworkTableInstance.getDefault().getTable("SmartDashboard").getEntry("Vision/Aiming/RequestedOmega").setDouble(0.0);
            drivetrain.setControl(new SwerveRequest.SwerveDriveBrake());
            return;
        }

        //Turn the target tag pose into a 2d pose
        Pose2d targetTagPose2d = targetTagPose.get().toPose2d();
        // calculate the angle to the target tag
        Translation2d robotToTag = targetTagPose2d.getTranslation().minus(robotPose.getTranslation());
        //where we want to be
        Rotation2d desiredAngle = new Rotation2d(robotToTag.getX(), robotToTag.getY());
        //get our current rotation in radians
        var currentHeading = robotPose.getRotation().getRadians();


        //calculate how much we need to turn to face the target tag
        var tx = desiredAngle.getRadians() - currentHeading;


        double output = controller.calculate(-tx, 0.0);
        
        //this is so that we dont turn too fast.
        //maxAngularVelocity is the max speed we can turn at
        output = Math.clamp(
            output,
            -maxAngularVelocity,
            maxAngularVelocity
        );

        NetworkTableInstance.getDefault().getTable("SmartDashboard").getEntry("Vision/Aiming/RequestedOmega").setDouble(output
        );
        //request drive train to turn
        drivetrain.setControl(
            turnRequest
                .withVelocityX(velocityX.getAsDouble())
                .withVelocityY(velocityY.getAsDouble())
                .withRotationalRate(output)
        );
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        drivetrain.setControl(new SwerveRequest.SwerveDriveBrake());
    }
}
