package dev.roadsense.triage;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

class FailureGrouperTest {

  @Test
  void groupsFailuresByComponentAndIgnoresPasses() throws Exception {
    final List<Outcome> all = new ArrayList<>(Fixtures.read(Fixtures.RSVERIFY, "rsverify.junit.xml"));
    all.addAll(Fixtures.read(Fixtures.CTEST, "ctest.xml"));
    final List<Ticket> t = new FailureGrouper().group(all);
    assertEquals(List.of("cpp/PlayerSession", "geometry/deskew", "preprocess/sync"),
        t.stream().map(Ticket::component).toList());
    final Ticket deskew = t.get(1);
    assertEquals(2, deskew.failures().size());
    assertEquals(Outcome.Severity.ERROR, deskew.severity()); // worst of error + warning
    assertTrue(deskew.title().startsWith("[error] geometry/deskew: 2 failures"));
  }

  @Test
  void warningOnlyComponentsSortAfterBlockingOnes() {
    final List<Ticket> t = new FailureGrouper().group(List.of(
        Fixtures.fail("a/warn", "w", Outcome.Severity.WARNING),
        Fixtures.fail("z/err", "e", Outcome.Severity.ERROR)));
    assertEquals("z/err", t.get(0).component());
    assertEquals(Outcome.Severity.WARNING, t.get(1).severity());
    assertEquals("[warning] a/warn: w", t.get(1).title());
  }

  @Test
  void ticketIdsAreStablePerComponent() {
    assertEquals(Ticket.idFor("geometry/deskew"), Ticket.idFor("geometry/deskew"));
    assertNotEquals(Ticket.idFor("geometry/deskew"), Ticket.idFor("geometry/rectify"));
    assertTrue(Ticket.idFor("x").matches("RS-[0-9A-F]{8}"));
  }

  @Test
  void noFailuresNoTickets() {
    assertTrue(new FailureGrouper().group(List.of()).isEmpty());
  }
}
