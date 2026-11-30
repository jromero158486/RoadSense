package dev.roadsense.triage;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

class MainTest {

  private record Run(int code, String out, String err) {}

  private static Run run(String... args) {
    final var out = new ByteArrayOutputStream();
    final var err = new ByteArrayOutputStream();
    final int code = Main.run(args, new PrintStream(out, true, StandardCharsets.UTF_8),
        new PrintStream(err, true, StandardCharsets.UTF_8));
    return new Run(code, out.toString(StandardCharsets.UTF_8), err.toString(StandardCharsets.UTF_8));
  }

  @Test
  void endToEndOnBothReportKinds(@TempDir Path dir) throws Exception {
    final Path ctest = dir.resolve("ctest.xml");
    final Path rsv = dir.resolve("rsverify.junit.xml");
    Files.writeString(ctest, Fixtures.CTEST.strip());
    Files.writeString(rsv, Fixtures.RSVERIFY.strip());
    final Path summary = dir.resolve("summary.md");
    final Run r = run("--junit", ctest.toString(), "--junit", rsv.toString(),
        "--tickets", dir.resolve("tickets").toString(), "--run", "build 7",
        "--summary", summary.toString());
    assertEquals(0, r.code(), r.err());
    assertTrue(r.out().startsWith("rs-triage: 7 cases, 4 failed, 1 skipped -> 3 open tickets"), r.out());
    assertEquals(r.out(), Files.readString(summary));
    try (var files = Files.list(dir.resolve("tickets"))) {
      assertEquals(3, files.count());
    }
    final Run again = run("--junit", rsv.toString(), "--tickets", dir.resolve("tickets").toString(),
        "--fail-on-open");
    assertEquals(1, again.code()); // blocking tickets still open
    assertTrue(again.out().contains("resolved [" + Ticket.idFor("cpp/PlayerSession") + "]"), again.out());
  }

  @Test
  void usageAndInputErrorsExit2(@TempDir Path dir) throws Exception {
    assertEquals(2, run().code());
    assertEquals(2, run("--junit").code());
    assertEquals(2, run("--bogus").code());
    final Path bad = dir.resolve("bad.xml");
    Files.writeString(bad, "<nope");
    final Run r = run("--junit", bad.toString(), "--tickets", dir.toString());
    assertEquals(2, r.code());
    assertTrue(r.err().contains("not valid XML"), r.err());
  }
}
