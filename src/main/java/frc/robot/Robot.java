// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

/**
 * Main Robot class running on the roboRIO.
 *
 * <p>WPILib automatically calls the methods in this class every 20 milliseconds (50 Hz). The
 * {@link CommandScheduler} runs in {@link #robotPeriodic()}, polling the Limelight 4 via
 * {@link RobotContainer} and switching the Power Distribution Hub / Mini Power Module light output
 * whenever someone is detected.
 */
public class Robot extends TimedRobot {
  private Command m_autonomousCommand;
  private final RobotContainer m_robotContainer;

  /**
   * Runs once when the roboRIO boots up. Initializes {@link RobotContainer}, which sets up the
   * Limelight 4, Power Distribution Hub, Mini Power Module outputs, and detection trigger.
   */
  public Robot() {
    m_robotContainer = new RobotContainer();
  }

  /**
   * Called every 20 ms across all robot modes (Disabled, Autonomous, Teleop, Test).
   *
   * <p>Running {@code CommandScheduler.getInstance().run()} here updates the Limelight 4 readings,
   * evaluates our person-detection trigger, powers the light when someone is detected, and updates
   * SmartDashboard telemetry.
   */
  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
  }

  /** Called once each time the robot enters Disabled mode. */
  @Override
  public void disabledInit() {
    // If nothing is currently detected when entering Disabled mode, ensure the light is off.
    if (!m_robotContainer.getDoorbellSubsystem().isPersonDetected()) {
      m_robotContainer.getDoorbellSubsystem().turnOffLight();
    }
  }

  @Override
  public void disabledPeriodic() {}

  /** Called once when Autonomous mode starts. */
  @Override
  public void autonomousInit() {
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();

    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  /** Called every 20 ms during Autonomous mode. */
  @Override
  public void autonomousPeriodic() {}

  /** Called once when Teleop (Operator Control) mode starts. */
  @Override
  public void teleopInit() {
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
  }

  /** Called every 20 ms during Teleop mode. */
  @Override
  public void teleopPeriodic() {}

  /** Called once when Test mode starts. */
  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  /** Called every 20 ms during Test mode. */
  @Override
  public void testPeriodic() {}

  /** Called once when starting in WPILib Robot Simulation. */
  @Override
  public void simulationInit() {}

  /** Called every 20 ms during WPILib Robot Simulation. */
  @Override
  public void simulationPeriodic() {}
}
