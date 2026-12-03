// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.PowerDistribution.ModuleType;

/**
 * The Constants class stores all hardware CAN IDs, port numbers, and vision settings in one
 * convenient place so you can easily adjust them to match your exact wiring.
 */
public final class Constants {

  /**
   * Settings for the Limelight 4 vision camera.
   */
  public static final class VisionConstants {
    // The NetworkTables name of your Limelight 4 (default is "limelight" in the web UI).
    public static final String kLimelightName = "limelight";

    // The Limelight 4 pipeline slot configured as a Neural Detector (0-9).
    // The roboRIO selects this pipeline automatically on startup.
    public static final int kDetectorPipelineIndex = 0;

    // Set to true to ONLY trigger when the Limelight 4 Neural Detector sees a "person"
    // (ignores chairs, backpacks, doors, etc.).
    // Set to false to trigger whenever the Limelight detects ANY valid target (tv == 1).
    public static final boolean kRequirePersonClass = true;

    // The class label produced by the Limelight 4 Neural Detector when it sees a person ("tclass").
    public static final String kPersonClassLabel = "person";

    // The class ID for "person" in the Limelight 4 Neural Detector model (0 in standard COCO /
    // YOLOv8 models). Used to scan ALL detected objects in "rawdetections" so a person is still
    // detected even when another object (like a chair) is larger in the frame.
    // Set to -1 if your custom model uses a different mapping and you only want to match "tclass".
    public static final int kPersonClassId = 0;

    // Minimum target area percentage (0.0 to 100.0) required to count as someone entering.
    // Increase this (e.g., to 2.0-5.0) if you only want the light to turn on when someone is close.
    public static final double kMinTargetAreaPercent = 0.5;

    // How long (in seconds) a person must be continuously detected before triggering the light.
    // Filters out single-frame false positives while still reacting almost instantly.
    public static final double kDetectionConfirmSeconds = 0.15;

    // How long (in seconds) to keep the light ON after the person leaves the camera view.
    // Prevents flickering if someone pauses or turns in the doorway. Set to 0.0 for instant off.
    public static final double kLightHoldSeconds = 3.0;

    // If the Limelight 4 heartbeat ("hb") stops updating for longer than this many seconds after
    // connecting, treat the camera as disconnected so stale NetworkTables values don't stick ON.
    public static final double kHeartbeatTimeoutSeconds = 1.0;

    // Horizontal angle threshold (in degrees from the camera crosshair) used to describe WHERE
    // a person is in the camera view:
    //   tx < -kCenterZoneToleranceDegrees -> "LEFT"
    //   tx >  kCenterZoneToleranceDegrees -> "RIGHT"
    //   in between                        -> "CENTER"
    public static final double kCenterZoneToleranceDegrees = 5.0;

    // How often (in seconds) to print an updated location message to the Driver Station Console /
    // Riolog while a person stays in view. (Prevents flooding the console 50 times per second.)
    public static final double kConsoleLogIntervalSeconds = 1.0;
  }

  /**
   * Settings for the Power Distribution System (REV PDH / CTRE PDP),
   * Mini Power Distribution (REV Mini Power Module), and Light output.
   */
  public static final class PowerConstants {
    // CAN ID of the Power Distribution Hub (REV PDH default is 1; CTRE PDP default is 0).
    public static final int kPowerDistributionCanId = 1;

    // Module type: ModuleType.kRev for REV Power Distribution Hub (PDH),
    // or ModuleType.kCTRE for CTRE Power Distribution Panel (PDP).
    public static final ModuleType kPowerDistributionType = ModuleType.kRev;

    // Optional roboRIO Relay port (0-3) if your light is wired through a VEX Spike Relay
    // powered by the Mini Power Module.
    public static final int kLightRelayPort = 0;

    // Optional roboRIO Digital Output (DIO) port (0-9) if your light has a logic signal wire.
    public static final int kLightDioPort = 0;
  }

  /**
   * Settings for driver/operator controllers (used for manual testing override).
   */
  public static final class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }
}
