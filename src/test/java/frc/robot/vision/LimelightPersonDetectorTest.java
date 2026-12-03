package frc.robot.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class LimelightPersonDetectorTest {

  private NetworkTableInstance m_nt;
  private NetworkTable m_table;

  @BeforeEach
  void setUp() {
    m_nt = NetworkTableInstance.create();
    m_table = m_nt.getTable("limelight");
  }

  @AfterEach
  void tearDown() {
    m_nt.close();
  }

  private static double[] makeRawDetection(int classId, double area) {
    return makeRawDetection(classId, 0.0, 0.0, area);
  }

  private static double[] makeRawDetection(int classId, double tx, double ty, double area) {
    return new double[] {
      classId, tx, ty, area, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    };
  }

  private static double[] concat(double[]... arrays) {
    int total = 0;
    for (double[] a : arrays) {
      total += a.length;
    }
    double[] result = new double[total];
    int offset = 0;
    for (double[] a : arrays) {
      System.arraycopy(a, 0, result, offset, a.length);
      offset += a.length;
    }
    return result;
  }

  @Test
  void setsPipelineOnConstruction() {
    new LimelightPersonDetector(m_table, 2, true, "person", 0, 0.5, 0.15, 3.0, 1.0);
    assertEquals(2.0, m_table.getEntry("pipeline").getDouble(-1.0));
  }

  @Test
  void detectsPersonInRawDetectionsEvenWhenPrimaryTargetIsNotPerson() {
    LimelightPersonDetector detector =
        new LimelightPersonDetector(m_table, 0, true, "person", 0, 0.5, 0.0, 0.0, 1.0);

    // Primary target is a large chair (classId 56), secondary detection is a person (classId 0).
    m_table.getEntry("tv").setDouble(1.0);
    m_table.getEntry("ta").setDouble(18.0);
    m_table.getEntry("tclass").setString("chair");
    m_table
        .getEntry("rawdetections")
        .setDoubleArray(concat(makeRawDetection(56, 18.0), makeRawDetection(0, 4.2), makeRawDetection(0, 6.5)));

    detector.update(1.0);

    assertTrue(detector.isPersonCurrentlyVisible());
    assertTrue(detector.isPersonDetected());
    assertEquals(2, detector.getDetectedPersonCount());
    assertEquals(6.5, detector.getLargestPersonArea(), 1e-6);
  }

  @Test
  void ignoresNonPersonObjectsAndTooSmallPeople() {
    LimelightPersonDetector detector =
        new LimelightPersonDetector(m_table, 0, true, "person", 0, 1.0, 0.0, 0.0, 1.0);

    m_table.getEntry("tv").setDouble(1.0);
    m_table.getEntry("ta").setDouble(10.0);
    m_table.getEntry("tclass").setString("chair");
    m_table
        .getEntry("rawdetections")
        .setDoubleArray(concat(makeRawDetection(56, 10.0), makeRawDetection(0, 0.4)));

    detector.update(1.0);

    assertFalse(detector.isPersonCurrentlyVisible());
    assertFalse(detector.isPersonDetected());
    assertEquals(0, detector.getDetectedPersonCount());
  }

  @Test
  void fallsBackToTclassWhenRawDetectionsNotUsed() {
    LimelightPersonDetector detector =
        new LimelightPersonDetector(m_table, 0, true, "person", -1, 0.5, 0.0, 0.0, 1.0);

    m_table.getEntry("tv").setDouble(1.0);
    m_table.getEntry("ta").setDouble(3.0);
    m_table.getEntry("tclass").setString("Person");

    detector.update(1.0);

    assertTrue(detector.isPersonCurrentlyVisible());
    assertTrue(detector.isPersonDetected());
    assertEquals(1, detector.getDetectedPersonCount());
  }

  @Test
  void debouncesSingleFrameGlitchesAndHoldsLightAfterPersonLeaves() {
    LimelightPersonDetector detector =
        new LimelightPersonDetector(m_table, 0, true, "person", 0, 0.5, 0.15, 3.0, 1.0);

    // 1. Single-frame false positive at t = 1.00, gone at t = 1.02 -> should NOT trigger.
    m_table.getEntry("rawdetections").setDoubleArray(makeRawDetection(0, 5.0));
    detector.update(1.00);
    assertTrue(detector.isPersonCurrentlyVisible());
    assertFalse(detector.isPersonDetected());

    m_table.getEntry("rawdetections").setDoubleArray(new double[0]);
    detector.update(1.02);
    assertFalse(detector.isPersonCurrentlyVisible());
    assertFalse(detector.isPersonDetected());

    // 2. Real person enters at t = 2.00 and stays past 0.15s confirm threshold.
    m_table.getEntry("rawdetections").setDoubleArray(makeRawDetection(0, 5.0));
    detector.update(2.00);
    assertFalse(detector.isPersonDetected());

    detector.update(2.14);
    assertFalse(detector.isPersonDetected());

    detector.update(2.15);
    assertTrue(detector.isPersonDetected());

    // 3. Person leaves at t = 2.50 -> stays ON for 3.0s hold window, turns OFF at t = 5.50.
    detector.update(2.50);
    assertTrue(detector.isPersonDetected());

    m_table.getEntry("rawdetections").setDoubleArray(new double[0]);
    detector.update(2.52);
    assertFalse(detector.isPersonCurrentlyVisible());
    assertTrue(detector.isPersonDetected());

    detector.update(5.49);
    assertTrue(detector.isPersonDetected());

    detector.update(5.50);
    assertFalse(detector.isPersonDetected());
  }

  @Test
  void clearsDetectionWhenLimelightHeartbeatStops() {
    LimelightPersonDetector detector =
        new LimelightPersonDetector(m_table, 0, true, "person", 0, 0.5, 0.0, 0.0, 1.0);

    m_table.getEntry("hb").setDouble(10.0);
    m_table.getEntry("rawdetections").setDoubleArray(makeRawDetection(0, 5.0));
    detector.update(1.0);
    assertTrue(detector.isConnected());
    assertTrue(detector.isPersonDetected());

    // Heartbeat stays stuck at 10.0 beyond the 1.0s timeout.
    detector.update(2.05);
    assertFalse(detector.isConnected());
    assertFalse(detector.isPersonCurrentlyVisible());
    assertFalse(detector.isPersonDetected());
  }

  @Test
  void reportsLargestPersonLocationZoneAndSummary() {
    LimelightPersonDetector detector =
        new LimelightPersonDetector(m_table, 0, true, "person", 0, 0.5, 0.0, 2.0, 1.0);

    // No one detected initially
    detector.update(1.0);
    assertEquals("NONE", detector.getPersonLocationZone());
    assertEquals("No one detected", detector.getPersonLocationSummary());

    // Large chair on the right, smaller person on the center, largest person on the LEFT (-12.5 deg)
    m_table
        .getEntry("rawdetections")
        .setDoubleArray(
            concat(
                makeRawDetection(56, 20.0, 0.0, 25.0),
                makeRawDetection(0, 1.0, 0.0, 3.0),
                makeRawDetection(0, -12.5, 2.5, 8.0)));
    detector.update(2.0);
    assertEquals(-12.5, detector.getPersonHorizontalOffsetDegrees(), 1e-6);
    assertEquals(2.5, detector.getPersonVerticalOffsetDegrees(), 1e-6);
    assertEquals("LEFT", detector.getPersonLocationZone());
    assertTrue(detector.getPersonLocationSummary().startsWith("LEFT (tx: -12.5 deg, ty: 2.5 deg"));

    // Person moves to CENTER (tx = 2.0 deg)
    m_table.getEntry("rawdetections").setDoubleArray(makeRawDetection(0, 2.0, -1.0, 7.5));
    detector.update(3.0);
    assertEquals("CENTER", detector.getPersonLocationZone());

    // Person moves to RIGHT (tx = 14.0 deg)
    m_table.getEntry("rawdetections").setDoubleArray(makeRawDetection(0, 14.0, 0.5, 6.0));
    detector.update(4.0);
    assertEquals("RIGHT", detector.getPersonLocationZone());

    // Person leaves view -> enters hold window
    m_table.getEntry("rawdetections").setDoubleArray(new double[0]);
    detector.update(4.5);
    assertEquals("NONE", detector.getPersonLocationZone());
    assertTrue(detector.isPersonDetected());
    assertTrue(detector.getPersonLocationSummary().startsWith("HOLDING"));
  }
}
