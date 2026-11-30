package dev.roadsense.triage;

import java.io.IOException;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

/**
 * {@code rs-triage --junit REPORT.xml [--junit ...] --tickets DIR [--run LABEL] [--summary FILE.md]
 * [--fail-on-open]}.
 */
public final class Main {

  private Main() {}

  public static void main(String[] args) {
    System.exit(run(args, System.out, System.err));
  }

  static int run(String[] args, PrintStream out, PrintStream err) {
    final List<Path> reports = new ArrayList<>();
    Path tickets = null;
    Path summary = null;
    String label = "local run";
    boolean failOnOpen = false;
    for (int i = 0; i < args.length; i++) {
      final String a = args[i];
      final boolean hasValue = i + 1 < args.length;
      switch (a) {
        case "--junit" -> { if (hasValue) { reports.add(Path.of(args[++i])); } else { return usage(err); } }
        case "--tickets" -> { if (hasValue) { tickets = Path.of(args[++i]); } else { return usage(err); } }
        case "--summary" -> { if (hasValue) { summary = Path.of(args[++i]); } else { return usage(err); } }
        case "--run" -> { if (hasValue) { label = args[++i]; } else { return usage(err); } }
        case "--fail-on-open" -> failOnOpen = true;
        default -> { err.println("rs-triage: unexpected argument '" + a + "'"); return usage(err); }
      }
    }
    if (reports.isEmpty() || tickets == null) {
      return usage(err);
    }
    final List<Outcome> outcomes = new ArrayList<>();
    final JUnitXmlReader reader = new JUnitXmlReader();
    try {
      for (Path r : reports) {
        outcomes.addAll(reader.read(r));
      }
    } catch (JUnitXmlReader.ReportException e) {
      err.println("rs-triage: " + e.getMessage());
      return 2;
    }
    final List<Ticket> grouped = new FailureGrouper().group(outcomes);
    final MarkdownTicketStore.SyncResult result;
    try {
      result = new MarkdownTicketStore(tickets).sync(grouped, label);
    } catch (IOException e) {
      err.println("rs-triage: cannot update tickets: " + e.getMessage());
      return 2;
    }
    final String text = summarize(outcomes, grouped, result);
    out.print(text);
    if (summary != null) {
      try {
        Files.writeString(summary, text, StandardCharsets.UTF_8);
      } catch (IOException e) {
        err.println("rs-triage: cannot write summary: " + e.getMessage());
        return 2;
      }
    }
    final boolean blocking = grouped.stream().anyMatch(t -> t.severity() == Outcome.Severity.ERROR);
    return failOnOpen && blocking ? 1 : 0;
  }

  static String summarize(List<Outcome> outcomes, List<Ticket> tickets, MarkdownTicketStore.SyncResult r) {
    final long failed = outcomes.stream().filter(Outcome::failed).count();
    final long skipped = outcomes.stream().filter(o -> o.status() == Outcome.Status.SKIPPED).count();
    final StringBuilder b = new StringBuilder();
    b.append("rs-triage: ").append(outcomes.size()).append(" cases, ").append(failed)
        .append(" failed, ").append(skipped).append(" skipped -> ").append(tickets.size())
        .append(" open tickets\n");
    b.append("  created ").append(r.created()).append(", updated ").append(r.updated())
        .append(", unchanged ").append(r.unchanged()).append(", reopened ").append(r.reopened())
        .append(", resolved ").append(r.resolved()).append('\n');
    for (Ticket t : tickets) {
      b.append("  ").append(t.id()).append(' ').append(t.title()).append('\n');
    }
    return b.toString();
  }

  private static int usage(PrintStream err) {
    err.println("usage: rs-triage --junit REPORT.xml [--junit ...] --tickets DIR [--run LABEL]"
        + " [--summary FILE.md] [--fail-on-open]");
    return 2;
  }
}
