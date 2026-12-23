// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.*;

import java.util.List;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.Orchestra;
import com.ctre.phoenix6.swerve.SwerveRequest;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.kinematics.ChassisVelocities;

import org.wpilib.framework.RobotBase;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.command2.sysid.SysIdRoutine.Direction;

import frc.robot.commands.AimAtTag;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Vision.Vision;
import frc.robot.subsystems.Vision.VisionConstants;
import frc.robot.subsystems.Vision.VisionIO;
import frc.robot.subsystems.Vision.VisionIOPhotonVision;
import frc.robot.subsystems.Vision.VisionIOPhotonVisionSim;

import frc.robot.subsystems.Music.MusicSubsystem;

// PathPlanner Imports
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

public class RobotContainer {
    
    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    //The maximum speed at which the robot is allowed to
    //rotate around its Z/Vertical axis (In radians/second)
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

    /* Setting up bindings for necessary control of the swerve drive platform */
    //How the drivetrain should move.
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            //.withDeadband sets a minimum transitional speed
            //withRotationalDeadband does the same thing
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); 
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

    //Telementry logger for the swerve drive platform, to be used in the SmartDashboard
    private final Telemetry logger = new Telemetry(MaxSpeed);

    //Joystick Declaration
    private final CommandXboxController joystick = new CommandXboxController(0);

    //Make the DT
    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    private final SwerveRequest.ApplyRobotVelocity pathPlannerDrive =
            new SwerveRequest.ApplyRobotVelocity(); 
            
    private final Vision vision = new Vision(
        drivetrain::addVisionMeasurement,
        createCameraIO(VisionConstants.frontLeftCameraName, VisionConstants.robotToFrontLeftCamera),
        createCameraIO(VisionConstants.frontRightCameraName, VisionConstants.robotToFrontRightCamera)
    );

    //Choose auto and choose mirror.
    private Selectable<Command> autoChooser;
    private final Selectable<Boolean> mirrorChooser = new Selectable<>();

    //Music subsystem
    private final MusicSubsystem musicSubsystem = new MusicSubsystem(
        List.of(
            drivetrain.getModule(0).getDriveMotor(), // Front Left
            drivetrain.getModule(1).getDriveMotor(), // Front Right
            drivetrain.getModule(2).getDriveMotor(), // Back Left
            drivetrain.getModule(3).getDriveMotor()  // Back Right
        )
    );

    public RobotContainer() {
        //registers vision as a subsystem
        //this allowed the scheduler to call the periodic method of vision
        CommandScheduler.getInstance().registerSubsystem(vision);

        //Currently does nothing since the commands are commented out in configureNamedCommands()
        configureNamedCommands();

        //Autonomous
        NetworkTableInstance.getDefault().getTable("SmartDashboard").getEntry("Auto/HeadingDeg").setDouble(0.0);
        NetworkTableInstance.getDefault().getTable("SmartDashboard").getEntry("Auto/RequestedOmega").setDouble(0.0);

        //Depends on where you are on the field,
        //for autos.
        mirrorChooser.addDefault("Don't Mirror (Blue)", false);
        mirrorChooser.add("Mirror Path (Red)", true);
        Tunables.publish("Manual Mirror Override", mirrorChooser);

        //Configures pathPlanner with the drivetrains
        //pose, resetPose, and getRobotRelativeSpeeds methods
        configureAutoBuilder();
        //builds the autoChooser
        autoChooser = AutoBuilder.buildAutoChooser();

        Tunables.publish("Auto Mode", autoChooser);
                NetworkTableInstance.getDefault().getTable("SmartDashboard").getEntry("Auto/HeadingDeg").setDouble(drivetrain.getState().Pose.getRotation().getDegrees());
        
        //Connects controller's buttons //--Walter--//
        configureBindings();
    }
    
    //Ran for simulations, creates fake cameras //--Walter--//
    private VisionIO createCameraIO(String name, Transform3d robotToCamera) {
        if (RobotBase.isSimulation()) {
            //creates a new VisionIOPhotonVisionSim object and returns it
            return new VisionIOPhotonVisionSim(name, robotToCamera, () -> drivetrain.getState().Pose);
        }
        return new VisionIOPhotonVision(name, robotToCamera);
    }


    private void configureNamedCommands() {
        // NamedCommands.registerCommand("Spin90", new TurnToHeading(drivetrain, 90.0));
        // NamedCommands.registerCommand("Spin180", new TurnToHeading(drivetrain, 180.0));
    }

    private void configureAutoBuilder() {
        try {
            RobotConfig config = RobotConfig.fromGUISettings();
            AutoBuilder.configure(
                () -> drivetrain.getState().Pose,
                drivetrain::resetPose,
                drivetrain::getRobotRelativeSpeeds,
                (speeds, feedforwards) -> driveRobotRelative(speeds),
                new PPHolonomicDriveController(
                    new PIDConstants(5.0, 0.0, 0.0), //Drive PID
                    new PIDConstants(6.0, 0.0, 0.4) //Rotation PID
                ),
                config,
                () -> mirrorChooser.getSelected() != null ? mirrorChooser.getSelected() : false,
                drivetrain
            );
        } catch (Exception e) {
            System.err.println("Failed to configure PathPlanner AutoBuilder: " + e);
        }
    }

    private void driveRobotRelative(ChassisVelocities speeds) {
        NetworkTableInstance.getDefault().getTable("SmartDashboard").getEntry("Auto/RequestedOmega").setDouble(speeds.omega);
        drivetrain.setControl(pathPlannerDrive.withVelocity(speeds));

    }

    // configures the buttons for the controller
    //so the controller can use the buttons and do stuff.
    private void configureBindings() {
        drivetrain.setDefaultCommand(
            drivetrain.applyRequest(() ->
                drive.withVelocityX(-joystick.getLeftY() * MaxSpeed) 
                    .withVelocityY(-joystick.getLeftX() * MaxSpeed) 
                    .withRotationalRate(-joystick.getRightX() * MaxAngularRate) 
            )
        );

        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        joystick.a().whileTrue(drivetrain.applyRequest(() -> brake));
        joystick.b().whileTrue(drivetrain.applyRequest(() ->
            point.withModuleDirection(new Rotation2d(-joystick.getLeftY(), -joystick.getLeftX()))
        ));

        // SysId (System Identification) routines
        joystick.view().and(joystick.y()).whileTrue(drivetrain.sysIdDynamic(Direction.FORWARD));
        joystick.view().and(joystick.x()).whileTrue(drivetrain.sysIdDynamic(Direction.REVERSE));
        joystick.menu().and(joystick.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.FORWARD));
        joystick.menu().and(joystick.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.REVERSE));

        // Reset heading
        joystick.view().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));
        
        joystick.dpadDown().whileTrue(
            new AimAtTag(
                drivetrain, 
                vision, 
                29, 
                MaxAngularRate,
                //lamda
                //Srihaas: Explain what a lambda is to the readers, walter
                () -> -joystick.getLeftY() * MaxSpeed,
                () -> -joystick.getLeftX() * MaxSpeed
                )
        );        

        // 90 degrees is LB, 180 is RB
        //joystick.leftBumper().onTrue(new TurnToHeading(drivetrain, 90.0));
        //joystick.rightBumper().onTrue(new TurnToHeading(drivetrain, 180.0));

        //region Music subsystem controls
        //must be held, i think, since
        //when you press it and hold the first
        //method plays, once, and when you let go
        //(onFalse) and it stops the music
        joystick.dpadUp().onTrue(Commands.runOnce(() -> 
            // Plays a random song from
            musicSubsystem.playRandomSong())
        );
        joystick.dpadUp().onFalse(Commands.runOnce(() ->
                musicSubsystem.stopMusic())
        );
        //endregion

        drivetrain.registerTelemetry(logger::telemeterize);
    }

    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }
}