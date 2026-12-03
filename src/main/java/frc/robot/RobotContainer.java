// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.DoorbellSubsystem;

/**
 * RobotContainer connects our sensors/triggers (Limelight 4 person detection) to our actions
 * (turning on the Light through the Power Distribution Hub and Mini Power Module).
 */
public class RobotContainer {

  // The subsystem managing the Limelight 4, Power Distribution Hub, Mini Power Module, and Light.
  private final DoorbellSubsystem m_doorbellSubsystem = new DoorbellSubsystem();

  // Optional Xbox controller on port 0 so you can also test the light manually by holding 'A'.
  private final CommandXboxController m_driverController =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);

  /** Constructs the RobotContainer and configures automatic detection triggers. */
  public RobotContainer() {
    configureBindings();
  }

  /**
   * Defines how the light reacts to the Limelight 4 and optional controller buttons:
   *
   * <ol>
   *   <li><b>Automatic Person Detection:</b> Whenever {@code m_doorbellSubsystem.isPersonDetected()}
   *       becomes {@code true}, the roboRIO commands the Power Distribution System & Mini Power
   *       Module to turn the light ON. When the person leaves the camera view, it turns the light
   *       OFF.
   *   <li><b>Manual Test Button:</b> Holding the Xbox controller's 'A' button also turns the light
   *       ON so you can test your wiring independently of the camera.
   * </ol>
   */
  private void configureBindings() {
    // Create a Trigger tied directly to the Limelight 4's person detection check.
    Trigger personDetectedTrigger = new Trigger(m_doorbellSubsystem::isPersonDetected);

    // Turn the light ON whenever a person is detected OR the manual test button (A) is held.
    personDetectedTrigger
        .or(m_driverController.a())
        .whileTrue(m_doorbellSubsystem.activateLightWhileDetectedCommand());
  }

  /** Returns the DoorbellSubsystem instance. */
  public DoorbellSubsystem getDoorbellSubsystem() {
    return m_doorbellSubsystem;
  }

  /**
   * Returns the command to run during Autonomous mode.
   * Since our Limelight trigger runs automatically via the CommandScheduler, no extra auto command
   * is needed.
   */
  public Command getAutonomousCommand() {
    return Commands.none();
  }
}
