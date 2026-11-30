package dev.roadsense.triage;

import java.io.ByteArrayInputStream;
import java.nio.charset.StandardCharsets;
import java.util.List;

final class Fixtures {
  private Fixtures() {}

  static final String CTEST = """
      <?xml version="1.0" encoding="UTF-8"?>
      <testsuite name="(empty)" tests="3" failures="1" skipped="1">
        <testcase name="Time.EpochIsDayZero" classname="Time.EpochIsDayZero" status="run"/>
        <testcase name="PlayerSession.RectifyStage" classname="PlayerSession.RectifyStage" status="fail">
          <failure message="Expected: (a) &lt; (b)">test_player.cpp:42 Failure</failure>
        </testcase>
        <testcase name="RealKitti.Drive0001" classname="RealKitti.Drive0001" status="notrun">
          <skipped message="KITTI_RAW_DIR not set"/>
        </testcase>
      </testsuite>
      """;

  static final String RSVERIFY = """
      <?xml version="1.0" encoding="UTF-8"?>
      <testsuites>
        <testsuite name="rsverify.kitti" tests="4" failures="2" errors="1">
          <testcase classname="preprocess/sync" name="sync.matches_official" time="0">
            <failure type="error" message="measured 97, expected == 108">expected: ==108</failure>
          </testcase>
          <testcase classname="geometry/deskew" name="deskew.improves_consistency" time="0">
            <failure type="error" message="measured 0.066">x</failure>
          </testcase>
          <testcase classname="geometry/deskew" name="deskew.correction_magnitude" time="0">
            <error type="warning" message="stage failed: no sweeps">y</error>
          </testcase>
          <testcase classname="player/session" name="player.frame_time" time="0"/>
        </testsuite>
      </testsuites>
      """;

  static List<Outcome> read(String xml, String source) throws JUnitXmlReader.ReportException {
    return new JUnitXmlReader().read(
        new ByteArrayInputStream(xml.strip().getBytes(StandardCharsets.UTF_8)), source);
  }

  static Outcome fail(String component, String name, Outcome.Severity severity) {
    return new Outcome("r.xml", component, name, Outcome.Status.FAIL, severity, "m", "");
  }
}
