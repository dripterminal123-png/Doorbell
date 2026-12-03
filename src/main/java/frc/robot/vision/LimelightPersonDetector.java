// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.vision;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.Constants.VisionConstants;

/**
 * Reads Limelight 4 Neural Detector data over NetworkTables to reliably detect when anyone enters
 * the camera's field of view.
 *
 * <p>Key features for doorway / entrance detection:
 * <ul>
 *   <li><b>Multi-object scanning ({@code rawdetections}):</b> Checks every object detected by the
 *       Limelight 4 Neural Detector, so a person walking in is still detected even if a larger
 *       background object (like a chair or backpack) is the primary target.
 *   <li><b>Primary target fallback ({@code tv} / {@code tclass}):</b> Also checks the primary
 *       target label so custom label maps or non-detector pipelines still work cleanly.
 *   <li><b>Confirm debounce &amp; hold timer:</b> Filters single-frame false positives and keeps
 *       the detection active smoothly without flickering as someone walks through.
 *   <li><b>Heartbeat monitoring ({@code hb}):</b> Detects if the Limelight 4 disconnects so stale
 *       NetworkTables values cannot leave the light stuck ON.
 * </ul>
 */
public class LimelightPersonDetector {

  // Each detection in Limelight's "rawdetections" NetworkTables double array has 12 values:
  // [classId, txnc, tync, ta, corner0_x, corner0_y, ..., corner3_x, corner3_y]
  //   index 0 (classId): Neural detector class number (0 = "person" in COCO/YOLOv8 models)
  //   index 1 (txnc):    Horizontal angle from camera center in degrees (- left, + right)
  //   index 2 (tync):    Vertical angle from camera center in degrees (+ up, - down)
  //   index 3 (ta):      Percentage of the camera image covered by the object (0.0 to 100.0)
  private static final int kRawDetectionStride = 12;
  private static final int kRawClassIdOffset = 0;
  private static final int kRawTxOffset = 1;
  private static final int kRawTyOffset = 2;
  private static final int kRawAreaOffset = 3;

  // NetworkTables entries read from / written to the Limelight 4 camera.
  private final NetworkTable m_table;
  private final NetworkTableEntry m_tvEntry;            // 1 if any valid target is seen, else 0
  private final NetworkTableEntry m_txEntry;            // Primary target horizontal offset (deg)
  private final NetworkTableEntry m_tyEntry;            // Primary target vertical offset (deg)
  private final NetworkTableEntry m_taEntry;            // Primary target area (% of frame)
  private final NetworkTableEntry m_tclassEntry;        // Primary target class label (e.g. "person")
  private final NetworkTableEntry m_rawDetectionsEntry; // Flat array of ALL detected objects
  private final NetworkTableEntry m_heartbeatEntry;     // Increments every frame when Limelight is alive
  private final NetworkTableEntry m_pipelineEntry;      // Write here to switch Limelight pipeline (0-9)
  private final NetworkTableEntry m_getPipeEntry;       // Read here to confirm active pipeline

  // Configuration thresholds passed in from VisionConstants.
  private final boolean m_requirePersonClass;
  private final String m_personClassLabel;
  private final int m_personClassId;
  private final double m_minTargetAreaPercent;
  private final double m_confirmSeconds;
  private final double m_holdSeconds;
  private final double m_heartbeatTimeoutSeconds;

  // Heartbeat tracking (detects if the Limelight loses power or network connection).
  private boolean m_hasSeenHeartbeat = false;
  private double m_lastHeartbeat = 0.0;
  private double m_lastHeartbeatTimestamp = 0.0;
  private boolean m_isConnected = false;

  // Cached per-cycle detection results (refreshed every 20 ms inside update()).
  private boolean m_isPersonVisibleRaw = false; // True if a person is in the current frame
  private boolean m_isPersonDetected = false;   // True after confirm debounce & during hold window
  private int m_detectedPersonCount = 0;        // Number of people currently visible in the frame
  private double m_largestPersonArea = 0.0;     // Area (%) of the closest / largest person
  private double m_largestPersonTx = 0.0;       // Horizontal angle (deg) of the largest person
  private double m_largestPersonTy = 0.0;       // Vertical angle (deg) of the largest person

  // Debounce & hold timers (in FPGA seconds).
  private double m_visibleSinceSeconds = Double.NaN;
  private double m_lastConfirmedSeconds = Double.NaN;

  /** Creates a detector using the default NetworkTables instance and {@link VisionConstants}. */
  public LimelightPersonDetector() {
    this(
        NetworkTableInstance.getDefault().getTable(VisionConstants.kLimelightName),
        VisionConstants.kDetectorPipelineIndex,
        VisionConstants.kRequirePersonClass,
        VisionConstants.kPersonClassLabel,
        VisionConstants.kPersonClassId,
        VisionConstants.kMinTargetAreaPercent,
        VisionConstants.kDetectionConfirmSeconds,
        VisionConstants.kLightHoldSeconds,
        VisionConstants.kHeartbeatTimeoutSeconds);
  }

  /**
   * Creates a detector backed by the given NetworkTable and configuration parameters.
   *
   * <p>This constructor allows full unit testing with an isolated {@link NetworkTableInstance}.
   */
  public LimelightPersonDetector(
      NetworkTable limelightTable,
      int detectorPipelineIndex,
      boolean requirePersonClass,
      String personClassLabel,
      int personClassId,
      double minTargetAreaPercent,
      double confirmSeconds,
      double holdSeconds,
      double heartbeatTimeoutSeconds) {
    m_table = limelightTable;
    m_tvEntry = m_table.getEntry("tv");
    m_txEntry = m_table.getEntry("tx");
    m_tyEntry = m_table.getEntry("ty");
    m_taEntry = m_table.getEntry("ta");
    m_tclassEntry = m_table.getEntry("tclass");
    m_rawDetectionsEntry = m_table.getEntry("rawdetections");
    m_heartbeatEntry = m_table.getEntry("hb");
    m_pipelineEntry = m_table.getEntry("pipeline");
    m_getPipeEntry = m_table.getEntry("getpipe");

    m_requirePersonClass = requirePersonClass;
    m_personClassLabel = personClassLabel != null ? personClassLabel.trim() : "";
    m_personClassId = personClassId;
    m_minTargetAreaPercent = minTargetAreaPercent;
    m_confirmSeconds = Math.max(0.0, confirmSeconds);
    m_holdSeconds = Math.max(0.0, holdSeconds);
    m_heartbeatTimeoutSeconds = Math.max(0.0, heartbeatTimeoutSeconds);

    // Command the Limelight 4 to use the configured Neural Detector pipeline on startup.
    setPipeline(detectorPipelineIndex);
  }

  /** Switches the Limelight 4 to the specified pipeline index (0-9). */
  public void setPipeline(int pipelineIndex) {
    m_pipelineEntry.setNumber(pipelineIndex);
  }

  /** Gets the currently active pipeline index reported by the Limelight 4 ("getpipe"). */
  public int getActivePipeline() {
    return (int) Math.round(m_getPipeEntry.getDouble(-1.0));
  }

  /**
   * Polls the Limelight 4 and updates cached detection, debounce, hold, and connection state.
   *
   * <p>Call this once per robot loop (20 ms) inside {@code Subsystem.periodic()}.
   */
  public void update() {
    update(Timer.getFPGATimestamp());
  }

  /**
   * Updates detection state using an explicit timestamp in seconds (useful for deterministic
   * testing).
   */
  public void update(double nowSeconds) {
    updateHeartbeat(nowSeconds);

    // If a physical Limelight was connected and then stopped sending heartbeats, ignore stale
    // NetworkTables entries so detection safely clears.
    if (m_hasSeenHeartbeat && !m_isConnected) {
      m_detectedPersonCount = 0;
      m_largestPersonArea = 0.0;
      m_largestPersonTx = 0.0;
      m_largestPersonTy = 0.0;
      m_isPersonVisibleRaw = false;
    } else {
      evaluateRawVisibility();
    }

    updateDebounceAndHold(nowSeconds);
  }

  /**
   * Checks the Limelight's heartbeat counter ("hb"). The Limelight increments this number every
   * frame; if it stops changing for longer than {@code m_heartbeatTimeoutSeconds}, we know the
   * camera disconnected.
   */
  private void updateHeartbeat(double nowSeconds) {
    double hb = m_heartbeatEntry.getDouble(0.0);
    if (hb > 0.0) {
      if (!m_hasSeenHeartbeat || hb != m_lastHeartbeat) {
        m_hasSeenHeartbeat = true;
        m_lastHeartbeat = hb;
        m_lastHeartbeatTimestamp = nowSeconds;
        m_isConnected = true;
      } else if ((nowSeconds - m_lastHeartbeatTimestamp) > m_heartbeatTimeoutSeconds) {
        m_isConnected = false;
      }
    }
  }

  /**
   * Scans the current Limelight frame to count how many people are visible and find the largest
   * (usually closest) person's area and position (tx, ty) in the camera view.
   */
  private void evaluateRawVisibility() {
    int personCount = 0;
    double largestArea = 0.0;
    double largestTx = 0.0;
    double largestTy = 0.0;

    // Read the flat array of all objects detected in this frame (12 numbers per object).
    double[] rawDetections = m_rawDetectionsEntry.getDoubleArray(new double[0]);
    int detectionCount = rawDetections.length / kRawDetectionStride;

    // Also read the primary target values as a fallback.
    double tv = m_tvEntry.getDouble(0.0);
    boolean hasValidTarget = (tv >= 1.0);
    double primaryArea = m_taEntry.getDouble(0.0);
    double primaryTx = m_txEntry.getDouble(0.0);
    double primaryTy = m_tyEntry.getDouble(0.0);
    String primaryClass = m_tclassEntry.getString("").trim();

    if (m_requirePersonClass) {
      // 1. Scan all objects reported in "rawdetections" for the person class ID.
      if (m_personClassId >= 0 && detectionCount > 0) {
        for (int i = 0; i < detectionCount; i++) {
          int base = i * kRawDetectionStride;
          int classId = (int) Math.round(rawDetections[base + kRawClassIdOffset]);
          double tx = rawDetections[base + kRawTxOffset];
          double ty = rawDetections[base + kRawTyOffset];
          double area = rawDetections[base + kRawAreaOffset];
          if (classId == m_personClassId && area >= m_minTargetAreaPercent) {
            personCount++;
            // Remember the largest person's area and (tx, ty) coordinates so we know WHERE they are.
            if (area > largestArea) {
              largestArea = area;
              largestTx = tx;
              largestTy = ty;
            }
          }
        }
      }

      // 2. Fallback to the primary target's "tclass" label (covers custom label maps where
      //    kPersonClassId is -1, or pipelines that only publish primary target entries).
      if (personCount == 0
          && hasValidTarget
          && primaryArea >= m_minTargetAreaPercent
          && m_personClassLabel.equalsIgnoreCase(primaryClass)) {
        personCount = 1;
        largestArea = primaryArea;
        largestTx = primaryTx;
        largestTy = primaryTy;
      }
    } else {
      // Any valid target mode: count all raw detections meeting area threshold, or fall back to tv.
      for (int i = 0; i < detectionCount; i++) {
        int base = i * kRawDetectionStride;
        double tx = rawDetections[base + kRawTxOffset];
        double ty = rawDetections[base + kRawTyOffset];
        double area = rawDetections[base + kRawAreaOffset];
        if (area >= m_minTargetAreaPercent) {
          personCount++;
          if (area > largestArea) {
            largestArea = area;
            largestTx = tx;
            largestTy = ty;
          }
        }
      }

      if (personCount == 0 && hasValidTarget && primaryArea >= m_minTargetAreaPercent) {
        personCount = 1;
        largestArea = primaryArea;
        largestTx = primaryTx;
        largestTy = primaryTy;
      }
    }

    // Save the results for this 20 ms cycle.
    m_detectedPersonCount = personCount;
    m_largestPersonArea = largestArea;
    m_largestPersonTx = largestTx;
    m_largestPersonTy = largestTy;
    m_isPersonVisibleRaw = (personCount > 0);
  }

  private static final double kTimeEpsilonSeconds = 1e-9;

  /**
   * Smooths out raw detections with two timers:
   * - Confirm debounce: requires a person to be visible continuously for {@code m_confirmSeconds}
   *   before triggering (blocks brief 1-frame glitches).
   * - Hold timer: keeps {@code m_isPersonDetected} true for {@code m_holdSeconds} after they leave
   *   the frame (prevents the light/status from flickering).
   */
  private void updateDebounceAndHold(double nowSeconds) {
    if (m_isPersonVisibleRaw) {
      if (Double.isNaN(m_visibleSinceSeconds)) {
        m_visibleSinceSeconds = nowSeconds;
      }

      if (m_isPersonDetected
          || (nowSeconds - m_visibleSinceSeconds) + kTimeEpsilonSeconds >= m_confirmSeconds) {
        m_isPersonDetected = true;
        m_lastConfirmedSeconds = nowSeconds;
      }
    } else {
      m_visibleSinceSeconds = Double.NaN;

      if (m_isPersonDetected) {
        boolean withinHoldWindow =
            !Double.isNaN(m_lastConfirmedSeconds)
                && (nowSeconds - m_lastConfirmedSeconds) + kTimeEpsilonSeconds < m_holdSeconds;
        if (!withinHoldWindow) {
          m_isPersonDetected = false;
        }
      }
    }
  }

  /**
   * Returns {@code true} if a person has been confirmed (passed debounce) and is currently visible
   * or within the post-detection hold window.
   */
  public boolean isPersonDetected() {
    return m_isPersonDetected;
  }

  /** Returns {@code true} if a person is visible in the current camera frame (before debounce). */
  public boolean isPersonCurrentlyVisible() {
    return m_isPersonVisibleRaw;
  }

  /** Returns the number of people currently visible in the camera frame. */
  public int getDetectedPersonCount() {
    return m_detectedPersonCount;
  }

  /** Returns the area (%) of the largest person currently detected, or {@code 0.0} if none. */
  public double getLargestPersonArea() {
    return m_largestPersonArea;
  }

  /**
   * Returns the horizontal offset angle (tx, in degrees) of the largest detected person. Negative
   * values mean the person is to the LEFT of the camera center; positive values mean RIGHT.
   */
  public double getPersonHorizontalOffsetDegrees() {
    return m_largestPersonTx;
  }

  /**
   * Returns the vertical offset angle (ty, in degrees) of the largest detected person. Positive
   * values mean ABOVE the camera center; negative values mean BELOW.
   */
  public double getPersonVerticalOffsetDegrees() {
    return m_largestPersonTy;
  }

  /**
   * Translates the detected person's horizontal angle (tx) into a simple human-readable zone:
   * "LEFT", "CENTER", "RIGHT", or "NONE" if no person is currently visible.
   */
  public String getPersonLocationZone() {
    if (!m_isPersonVisibleRaw) {
      return "NONE";
    }
    if (m_largestPersonTx < -VisionConstants.kCenterZoneToleranceDegrees) {
      return "LEFT";
    }
    if (m_largestPersonTx > VisionConstants.kCenterZoneToleranceDegrees) {
      return "RIGHT";
    }
    return "CENTER";
  }

  /**
   * Builds a human-readable message describing WHERE the Limelight sees someone, suitable for
   * printing to the Driver Station Console / Riolog or displaying on SmartDashboard.
   */
  public String getPersonLocationSummary() {
    if (m_isPersonVisibleRaw) {
      return String.format(
          "%s (tx: %.1f deg, ty: %.1f deg, area: %.1f%%, count: %d)",
          getPersonLocationZone(),
          m_largestPersonTx,
          m_largestPersonTy,
          m_largestPersonArea,
          m_detectedPersonCount);
    }
    if (m_isPersonDetected) {
      return "HOLDING (person recently seen, waiting for hold timer)";
    }
    return "No one detected";
  }

  /** Returns {@code true} if the Limelight 4 heartbeat ("hb") is actively updating. */
  public boolean isConnected() {
    return m_isConnected;
  }

  /** Returns {@code true} if the Limelight 4 reports any valid primary target ("tv" == 1). */
  public boolean hasValidTarget() {
    return m_tvEntry.getDouble(0.0) >= 1.0;
  }

  /** Gets the primary target horizontal offset ("tx") in degrees. */
  public double getHorizontalOffsetDegrees() {
    return m_txEntry.getDouble(0.0);
  }

  /** Gets the primary target vertical offset ("ty") in degrees. */
  public double getVerticalOffsetDegrees() {
    return m_tyEntry.getDouble(0.0);
  }

  /** Gets the primary target area ("ta") as a percentage of the image (0.0 to 100.0). */
  public double getTargetArea() {
    return m_taEntry.getDouble(0.0);
  }

  /** Gets the primary target Neural Detector class label ("tclass"), e.g. "person". */
  public String getDetectedClass() {
    return m_tclassEntry.getString("");
  }
}
