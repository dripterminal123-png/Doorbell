// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.wpilibj.DigitalOutput;
import edu.wpi.first.wpilibj.PowerDistribution;
import edu.wpi.first.wpilibj.Relay;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.PowerConstants;
import frc.robot.Constants.VisionConstants;
import frc.robot.vision.LimelightPersonDetector;

/**
 * DoorbellSubsystem coordinates all hardware components for detecting a person and turning on a light:
 *
 * <ul>
 *   <li><b>roboRIO:</b> Runs this Java code, reads camera data over the network, and commands the
 *       power system.
 *   <li><b>Limelight 4:</b> Runs a Neural Detector pipeline to detect anyone entering the camera
 *       view via {@link LimelightPersonDetector} (scanning all {@code rawdetections} objects,
 *       debouncing glitches, holding the light on smoothly, and monitoring camera heartbeat).
 *   <li><b>Power Distribution System (REV PDH):</b> Controlled over CAN via WPILib's
 *       {@link PowerDistribution} class. We toggle its 12V <b>Switchable Channel</b> using
 *       {@code m_pdh.setSwitchableChannel(true / false)}.
 *   <li><b>Mini Power Distribution (REV Mini Power Module - MPM):</b> A passive 6-channel 12V
 *       fused distribution block.
 *       <ul>
 *         <li><i>Wiring Option A (PDH Switchable Channel -> MPM -> Light):</i> The MPM receives 12V
 *             from the PDH's switchable channel and routes fused 12V power to the light whenever
 *             {@code setSwitchableChannel(true)} is called.
 *         <li><i>Wiring Option B (Always-On PDH -> MPM -> Relay/Switch -> Light):</i> If the MPM is
 *             wired to an always-on PDH channel (for example, to also power the Limelight 4), this
 *             subsystem also triggers a roboRIO {@link Relay} and {@link DigitalOutput} to switch
 *             the light on.
 *       </ul>
 *   <li><b>Light:</b> Turns ON when the Limelight 4 detects someone, and turns OFF when no one is
 *       detected.
 * </ul>
 */
public class DoorbellSubsystem extends SubsystemBase {

  // ---------------------------------------------------------------------------
  // 1. LIMELIGHT 4 PERSON DETECTOR (NetworkTables Interface)
  // ---------------------------------------------------------------------------
  // Scans Limelight 4 Neural Detector outputs ("rawdetections", "tv", "ta", "tclass", "hb"),
  // filters false-positive flickers, and holds the light ON smoothly when someone walks in.
  private final LimelightPersonDetector m_detector = new LimelightPersonDetector();

  // ---------------------------------------------------------------------------
  // 2. POWER DISTRIBUTION SYSTEM (REV PDH / CTRE PDP)
  // ---------------------------------------------------------------------------
  // Controls the main Power Distribution Hub over CAN and gives us software control
  // over the dedicated 12V Switchable Channel that feeds the Mini Power Module / Light.
  private final PowerDistribution m_pdh =
      new PowerDistribution(
          PowerConstants.kPowerDistributionCanId, PowerConstants.kPowerDistributionType);

  // ---------------------------------------------------------------------------
  // 3. OPTIONAL ROBORIO OUTPUTS FOR MINI POWER MODULE (Relay & DigitalOutput)
  // ---------------------------------------------------------------------------
  // Included so that if your Mini Power Module is wired to a constant 12V breaker
  // and switches the light through a Spike Relay or DIO transistor, it works automatically.
  private final Relay m_lightRelay =
      new Relay(PowerConstants.kLightRelayPort, Relay.Direction.kForward);
  private final DigitalOutput m_lightDio = new DigitalOutput(PowerConstants.kLightDioPort);

  // Tracks whether the light is currently commanded ON or OFF.
  private boolean m_isLightOn = false;

  // ---------------------------------------------------------------------------
  // 4. CONSOLE / SERIAL-STYLE LOGGING STATE (Driver Station Console / Riolog)
  // ---------------------------------------------------------------------------
  // Tracks the previous detection state and last print time so we immediately log
  // when someone appears, update periodically (or when they move LEFT/CENTER/RIGHT),
  // and log when they leave—without spamming 50 messages per second.
  private boolean m_wasPersonDetected = false;
  private String m_lastLoggedLocationZone = "NONE";
  private double m_lastConsoleLogTimestamp = Double.NEGATIVE_INFINITY;

  /** Creates a new DoorbellSubsystem and ensures the light starts in the OFF state. */
  public DoorbellSubsystem() {
    // Clear any sticky faults on the Power Distribution Hub at startup.
    m_pdh.clearStickyFaults();

    // Start with the light turned OFF.
    setLight(false);
  }

  // ===========================================================================
  // LIMELIGHT 4 DETECTION METHODS
  // ===========================================================================

  /**
   * Returns {@code true} if the Limelight 4 has detected someone entering (debounced to prevent
   * false flickers and held briefly after they step out of frame).
   */
  public boolean isPersonDetected() {
    return m_detector.isPersonDetected();
  }

  /** Returns {@code true} if a person is visible in the current camera frame (raw, un-debounced). */
  public boolean isPersonCurrentlyVisible() {
    return m_detector.isPersonCurrentlyVisible();
  }

  /** Returns the number of people currently visible in the camera frame. */
  public int getDetectedPersonCount() {
    return m_detector.getDetectedPersonCount();
  }

  /** Returns the area (%) of the largest detected person in the frame. */
  public double getLargestPersonArea() {
    return m_detector.getLargestPersonArea();
  }

  /** Returns {@code true} if the Limelight 4 heartbeat is actively updating over NetworkTables. */
  public boolean isLimelightConnected() {
    return m_detector.isConnected();
  }

  /** Switches the Limelight 4 to a different pipeline slot (0-9). */
  public void setLimelightPipeline(int pipelineIndex) {
    m_detector.setPipeline(pipelineIndex);
  }

  /**
   * Gets the horizontal offset angle ("tx") from the Limelight crosshair to the primary target in
   * degrees.
   */
  public double getHorizontalOffsetDegrees() {
    return m_detector.getHorizontalOffsetDegrees();
  }

  /**
   * Gets the vertical offset angle ("ty") from the Limelight crosshair to the primary target in
   * degrees.
   */
  public double getVerticalOffsetDegrees() {
    return m_detector.getVerticalOffsetDegrees();
  }

  /**
   * Gets the primary target area ("ta") as a percentage of the image (0.0 to 100.0).
   */
  public double getTargetArea() {
    return m_detector.getTargetArea();
  }

  /**
   * Gets the Neural Detector primary target class name ("tclass"), such as "person".
   */
  public String getDetectedClass() {
    return m_detector.getDetectedClass();
  }

  // ===========================================================================
  // POWER DISTRIBUTION, MINI POWER MODULE & LIGHT CONTROL METHODS
  // ===========================================================================

  /**
   * Turns the light ON or OFF using the Power Distribution System (and roboRIO outputs).
   *
   * @param turnOn {@code true} to supply power and turn on the light; {@code false} to turn it off.
   */
  public void setLight(boolean turnOn) {
    m_isLightOn = turnOn;

    // 1. Toggle the REV PDH Switchable Channel over CAN.
    //    When true, the PDH sends 12V out of its switchable port -> through the Mini Power Module
    //    -> to the Light!
    m_pdh.setSwitchableChannel(turnOn);

    // 2. Also toggle the roboRIO Relay and DigitalOutput ports in case the Mini Power Module
    //    is wired to an always-on PDH breaker and uses a Relay/DIO switch to control the light.
    m_lightRelay.set(turnOn ? Relay.Value.kForward : Relay.Value.kOff);
    m_lightDio.set(turnOn);
  }

  /** Turns the light ON. */
  public void turnOnLight() {
    setLight(true);
  }

  /** Turns the light OFF. */
  public void turnOffLight() {
    setLight(false);
  }

  /** Returns {@code true} if the light is currently commanded ON. */
  public boolean isLightOn() {
    return m_isLightOn;
  }

  /**
   * Command factory that turns the light ON while active and turns it OFF when ended.
   *
   * <p>{@code ignoringDisable(true)} allows the PDH switchable channel to still respond even when
   * the Driver Station is in Disabled mode.
   */
  public Command activateLightWhileDetectedCommand() {
    return startEnd(this::turnOnLight, this::turnOffLight).ignoringDisable(true);
  }

  // ===========================================================================
  // CONSOLE / DASHBOARD REPORTING (FRC Equivalent of a Serial Monitor)
  // ===========================================================================

  /**
   * Returns a simple zone string ("LEFT", "CENTER", "RIGHT", or "NONE") describing where the
   * Limelight currently sees a person in the camera frame.
   */
  public String getPersonLocationZone() {
    return m_detector.getPersonLocationZone();
  }

  /**
   * Returns a human-readable message describing where the Limelight sees someone (zone, tx/ty
   * angles in degrees, target area %, and person count).
   */
  public String getPersonLocationSummary() {
    return m_detector.getPersonLocationSummary();
  }

  /**
   * Prints clear, readable messages to the FRC Driver Station Console / VS Code Riolog
   * (using {@code System.out.println}, which works just like Arduino's Serial Monitor):
   *
   * <ul>
   *   <li>Prints immediately when a person is first detected, including WHERE they are.
   *   <li>While someone stays in view, prints an update whenever they move to a different zone
   *       (LEFT / CENTER / RIGHT) or every {@link VisionConstants#kConsoleLogIntervalSeconds}.
   *   <li>Prints a clear message when the person leaves the camera view.
   * </ul>
   */
  private void logPersonDetectionStatus(double nowSeconds) {
    boolean isDetected = isPersonDetected();
    String currentZone = getPersonLocationZone();
    String locationSummary = getPersonLocationSummary();

    if (isDetected && !m_wasPersonDetected) {
      // Person just entered the camera view -> log immediately!
      System.out.println("[Doorbell] Person detected! Where: " + locationSummary);
      m_lastConsoleLogTimestamp = nowSeconds;
      m_lastLoggedLocationZone = currentZone;
    } else if (isDetected) {
      // Person is still detected -> log if they moved to a new zone or the log interval elapsed.
      boolean zoneChanged = !currentZone.equals(m_lastLoggedLocationZone);
      boolean intervalElapsed =
          (nowSeconds - m_lastConsoleLogTimestamp) >= VisionConstants.kConsoleLogIntervalSeconds;

      if (zoneChanged || intervalElapsed) {
        System.out.println("[Doorbell] Still seeing someone! Where: " + locationSummary);
        m_lastConsoleLogTimestamp = nowSeconds;
        m_lastLoggedLocationZone = currentZone;
      }
    } else if (m_wasPersonDetected) {
      // Person has left the view and the hold timer expired -> log that the area is clear.
      System.out.println("[Doorbell] No one detected anymore. View is clear.");
      m_lastConsoleLogTimestamp = nowSeconds;
      m_lastLoggedLocationZone = "NONE";
    }

    m_wasPersonDetected = isDetected;
  }

  // ===========================================================================
  // PERIODIC LOOP (Runs every 20ms on the roboRIO)
  // ===========================================================================

  @Override
  public void periodic() {
    double nowSeconds = Timer.getFPGATimestamp();

    // 1. Poll the Limelight 4 once per 20ms cycle BEFORE Triggers evaluate isPersonDetected().
    m_detector.update(nowSeconds);

    // 2. Print where the Limelight sees someone to the Driver Station Console / Riolog
    //    (the FRC equivalent of a serial monitor).
    logPersonDetectionStatus(nowSeconds);

    // 3. Publish live human-readable status & location to SmartDashboard / Shuffleboard / Glass
    //    so you can also see WHERE the Limelight sees someone right on your laptop dashboard.
    String locationSummary = getPersonLocationSummary();
    String statusMessage =
        isPersonDetected()
            ? "Person detected! Where: " + locationSummary
            : "No one detected";
    SmartDashboard.putString("Doorbell/Status Message", statusMessage);
    SmartDashboard.putString("Doorbell/Person Location", getPersonLocationZone());
    SmartDashboard.putNumber(
        "Doorbell/Person Horizontal Offset (tx deg)",
        m_detector.getPersonHorizontalOffsetDegrees());
    SmartDashboard.putNumber(
        "Doorbell/Person Vertical Offset (ty deg)",
        m_detector.getPersonVerticalOffsetDegrees());
    SmartDashboard.putBoolean("Doorbell/Person Detected", isPersonDetected());
    SmartDashboard.putBoolean("Doorbell/Person Currently Visible", isPersonCurrentlyVisible());
    SmartDashboard.putNumber("Doorbell/People Count", getDetectedPersonCount());
    SmartDashboard.putBoolean("Doorbell/Light Commanded ON", m_isLightOn);
    SmartDashboard.putBoolean("Doorbell/PDH Switchable Channel ON", m_pdh.getSwitchableChannel());

    // 4. Limelight 4 raw telemetry
    SmartDashboard.putBoolean("Limelight4/Connected", isLimelightConnected());
    SmartDashboard.putNumber("Limelight4/Active Pipeline", m_detector.getActivePipeline());
    SmartDashboard.putBoolean("Limelight4/Target Valid (tv)", m_detector.hasValidTarget());
    SmartDashboard.putNumber("Limelight4/Largest Person Area (%)", getLargestPersonArea());
    SmartDashboard.putNumber("Limelight4/Target Area (ta %)", getTargetArea());
    SmartDashboard.putNumber("Limelight4/Horizontal Offset (tx deg)", getHorizontalOffsetDegrees());
    SmartDashboard.putNumber("Limelight4/Vertical Offset (ty deg)", getVerticalOffsetDegrees());
    SmartDashboard.putString("Limelight4/Detected Class (tclass)", getDetectedClass());

    // 5. Power Distribution telemetry
    SmartDashboard.putNumber("Power/PDH Voltage (V)", m_pdh.getVoltage());
    SmartDashboard.putNumber("Power/PDH Total Current (A)", m_pdh.getTotalCurrent());
  }
}
