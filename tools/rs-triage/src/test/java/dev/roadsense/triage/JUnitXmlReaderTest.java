package dev.roadsense.triage;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;

class JUnitXmlReaderTest {

  @Test
  void readsCtestReportWithGtestSuitesAsComponents() throws Exception {
    final List<Outcome> o = Fixtures.read(Fixtures.CTEST, "ctest.xml");
    assertEquals(3, o.size());
    assertEquals(Outcome.Status.PASS, o.get(0).status());
    assertEquals("cpp/Time", o.get(0).component());
    final Outcome failed = o.get(1);
    assertEquals(Outcome.Status.FAIL, failed.status());
    assertEquals("cpp/PlayerSession", failed.component());
    assertEquals(Outcome.Severity.ERROR, failed.severity());
    assertEquals("Expected: (a) < (b)", failed.message());
    assertEquals("test_player.cpp:42 Failure", failed.details());
    assertEquals(Outcome.Status.SKIPPED, o.get(2).status());
  }

  @Test
  void readsRsverifyReportWithComponentsAndSeverity() throws Exception {
    final List<Outcome> o = Fixtures.read(Fixtures.RSVERIFY, "rsverify.junit.xml");
    assertEquals(4, o.size());
    assertEquals("preprocess/sync", o.get(0).component());
    assertEquals(Outcome.Status.ERROR, o.get(2).status());
    assertEquals(Outcome.Severity.WARNING, o.get(2).severity());
    assertEquals(Outcome.Status.PASS, o.get(3).status());
    assertEquals("rsverify.junit.xml", o.get(3).source());
  }

  @Test
  void componentFallbacks() {
    assertEquals("geometry/deskew", JUnitXmlReader.componentOf("geometry/deskew", "x"));
    assertEquals("cpp/Rig", JUnitXmlReader.componentOf("", "Rig.Chain"));
    assertEquals("cpp/standalone", JUnitXmlReader.componentOf("standalone", "standalone"));
  }

  @Test
  void rejectsDoctypesSoExternalEntitiesCannotBeRead() {
    final String xxe = """
        <?xml version="1.0"?>
        <!DOCTYPE t [<!ENTITY x SYSTEM "file:///etc/passwd">]>
        <testsuites><testsuite><testcase classname="a/b" name="&x;"/></testsuite></testsuites>
        """;
    final var e = assertThrows(JUnitXmlReader.ReportException.class, () -> Fixtures.read(xxe, "evil.xml"));
    assertTrue(e.getMessage().startsWith("evil.xml: not valid XML"), e.getMessage());
  }

  @Test
  void rejectsMalformedAndForeignDocuments() {
    assertThrows(JUnitXmlReader.ReportException.class, () -> Fixtures.read("<testsuite>", "cut.xml"));
    final var e = assertThrows(JUnitXmlReader.ReportException.class,
        () -> Fixtures.read("<html/>", "page.xml"));
    assertTrue(e.getMessage().contains("root element is <html>"), e.getMessage());
  }
}
