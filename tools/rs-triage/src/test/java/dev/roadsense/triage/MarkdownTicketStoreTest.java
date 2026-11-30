package dev.roadsense.triage;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

class MarkdownTicketStoreTest {

  private static List<Ticket> tickets(Outcome... failures) {
    return new FailureGrouper().group(List.of(failures));
  }

  @Test
  void ticketLifecycleCreateUnchangedUpdateResolveReopen(@TempDir Path dir) throws Exception {
    final MarkdownTicketStore store = new MarkdownTicketStore(dir);
    final Outcome sync = Fixtures.fail("preprocess/sync", "sync.matches_official", Outcome.Severity.ERROR);
    final Outcome sync2 = Fixtures.fail("preprocess/sync", "sync.residual", Outcome.Severity.ERROR);
    final String id = Ticket.idFor("preprocess/sync");

    var r = store.sync(tickets(sync), "build 1");
    assertEquals(List.of(id), r.created());
    final Path file = dir.resolve(id + ".md");
    final String first = Files.readString(file);
    assertTrue(first.startsWith("<!-- rs-triage id=" + id + " status=open component=preprocess/sync"));
    assertTrue(first.contains("| `sync.matches_official` | r.xml | fail/error | m |"));

    r = store.sync(tickets(sync), "build 2");
    assertEquals(List.of(id), r.unchanged());
    assertEquals(first, Files.readString(file)); // same failures: file untouched

    r = store.sync(tickets(sync, sync2), "build 3");
    assertEquals(List.of(id), r.updated());
    assertTrue(Files.readString(file).contains("sync.residual"));

    r = store.sync(List.of(), "build 4");
    assertEquals(List.of(id), r.resolved());
    assertEquals(0, r.openCount());
    final String closed = Files.readString(file);
    assertTrue(closed.contains("status=resolved"));
    assertTrue(closed.contains("**Resolved** in build 4"));

    r = store.sync(List.of(), "build 5");
    assertTrue(r.resolved().isEmpty()); // already resolved

    r = store.sync(tickets(sync), "build 6");
    assertEquals(List.of(id), r.reopened());
    assertTrue(Files.readString(file).contains("status=open"));
  }

  @Test
  void updatesSeverityMessageAndDetailsForTheSameCase(@TempDir Path dir) throws Exception {
    final var store = new MarkdownTicketStore(dir);
    final String component = "geometry/deskew";
    final String id = Ticket.idFor(component);
    final Path file = dir.resolve(id + ".md");
    final Outcome initial = new Outcome("r.xml", component, "residual", Outcome.Status.FAIL,
        Outcome.Severity.WARNING, "above limit", "measured 0.4");
    store.sync(tickets(initial), "build 1");

    final var severity = new Outcome("r.xml", component, "residual", Outcome.Status.FAIL,
        Outcome.Severity.ERROR, "above limit", "measured 0.4");
    assertEquals(List.of(id), store.sync(tickets(severity), "build 2").updated());
    assertTrue(Files.readString(file).contains("- severity: error"));

    final var message = new Outcome("r.xml", component, "residual", Outcome.Status.FAIL,
        Outcome.Severity.ERROR, "new limit exceeded", "measured 0.4");
    assertEquals(List.of(id), store.sync(tickets(message), "build 3").updated());
    assertTrue(Files.readString(file).contains("new limit exceeded"));

    final var details = new Outcome("r.xml", component, "residual", Outcome.Status.FAIL,
        Outcome.Severity.ERROR, "new limit exceeded", "measured 0.8");
    assertEquals(List.of(id), store.sync(tickets(details), "build 4").updated());
    assertTrue(Files.readString(file).contains("measured 0.8"));
    assertEquals(List.of(id), store.sync(tickets(details), "build 5").unchanged());
  }

  @Test
  void ignoresUnrelatedMarkdownFiles(@TempDir Path dir) throws Exception {
    Files.writeString(dir.resolve("README.md"), "# notes\n");
    final var r = new MarkdownTicketStore(dir).sync(List.of(), "build 1");
    assertTrue(r.resolved().isEmpty());
    assertEquals("# notes\n", Files.readString(dir.resolve("README.md")));
  }

  @Test
  void escapesTableCells(@TempDir Path dir) throws Exception {
    final Outcome o = new Outcome("r.xml", "io/validation", "io.extract_valid", Outcome.Status.FAIL,
        Outcome.Severity.ERROR, "a | b\nc", "trace");
    new MarkdownTicketStore(dir).sync(tickets(o), "b");
    final String text = Files.readString(dir.resolve(Ticket.idFor("io/validation") + ".md"));
    assertTrue(text.contains("a \\| b c"), text);
    assertTrue(text.contains("<details><summary>io.extract_valid</summary>"));
  }
}
