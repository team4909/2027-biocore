// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.HootAutoReplay;

import org.wpilib.framework.TimedRobot;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;

public class Robot extends TimedRobot {
    private Command m_autonomousCommand;
    private String lastDriveStatus = "";
    private int disabledCycles;

    private final RobotContainer m_robotContainer;
    

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
        .withTimestampReplay()
        .withJoystickReplay();

    public Robot() {
        var profile = RobotProfile.current();
        System.out.println("Detected chassis: " + (profile.red() ? "RED" : "BLUE")
                + " | CAN bus: " + profile.drivetrainBus());
        m_robotContainer = new RobotContainer();
    }

    @Override
    public void robotPeriodic() {
        m_timeAndJoystickReplay.update();
        CommandScheduler.getInstance().run(); 
    }

    @Override
    public void disabledStart() {}

    @Override
    public void disabledPeriodic() {
        if (disabledCycles++ % 100 != 0) return;
        var drive = m_robotContainer.drivetrain;
        int motors = 0;
        int encoders = 0;
        for (var module : drive.getModules()) {
            if (module.getDriveMotor().isConnected()) motors++;
            if (module.getSteerMotor().isConnected()) motors++;
            if (module.getEncoder().isConnected()) encoders++;
        }
        String status = "Drive connections: motors=" + motors + "/8 encoders=" + encoders
                + "/4 Pigeon=" + drive.getPigeon2().isConnected()
                + " odometry=" + drive.isOdometryValid();
        if (!status.equals(lastDriveStatus)) {
            System.out.println(status);
            lastDriveStatus = status;
        }
    }

    @Override
    public void disabledEnd() {}

    @Override
    public void autonomousStart() {
        m_autonomousCommand = m_robotContainer.getAutonomousCommand();

        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(m_autonomousCommand);
        }
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void autonomousEnd() {}

    @Override
    public void teleopStart() {
        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().cancel(m_autonomousCommand);
        }
    }

    @Override
    public void teleopPeriodic() {}

    @Override
    public void teleopEnd() {}

    @Override
    public void utilityStart() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void utilityPeriodic() {}

    @Override
    public void utilityEnd() {}

    @Override
    public void simulationPeriodic() {}
}
