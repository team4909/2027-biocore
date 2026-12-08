package frc.robot.commands;

import java.util.Set;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.vision.VisionConstants;

public final class DriveToTag {
    // Distance from the tag to the center of the robot at the goal.
    private static final double STANDOFF_METERS = 1.0;
    // Linear limits in m/s and m/s², followed by angular limits in rad/s and rad/s².
    private static final PathConstraints CONSTRAINTS =
            new PathConstraints(0.2, 0.2, Math.PI, Math.PI);
    private DriveToTag() {}

    public static Command create(CommandSwerveDrivetrain drivetrain, int targetTagId) {
        return Commands.defer(() -> {
            // Use the same field layout as AimAtTag.
            var tagPose = VisionConstants.aprilTagLayout.getTagPose(targetTagId);
            if (tagPose.isEmpty()) {
                return Commands.none();
            }

            Pose2d tagPose2d = tagPose.get().toPose2d();
            var parkingPosition = tagPose2d.transformBy(
                    new Transform2d(STANDOFF_METERS, 0.0, Rotation2d.kZero))
                    .getTranslation();

            // Face the tag from the parking spot.
            var parkingToTag = tagPose2d.getTranslation().minus(parkingPosition);
            Pose2d goal = new Pose2d(parkingPosition, parkingToTag.getAngle());

            // AutoBuilder tracks this field goal using the drivetrain's estimated pose.
            return AutoBuilder.pathfindToPose(goal, CONSTRAINTS, 0.0);
        }, Set.of(drivetrain)).withName("DriveToTag" + targetTagId);
    }
}
