package dev.roadsense.triage;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;

/**
 * Tickets as Markdown files ({@code RS-XXXXXXXX.md}) in a folder, so they can be reviewed in Git.
 * The first line is a machine-readable header with id, status, component and failure signature.
 */
public final class MarkdownTicketStore {

  public record SyncResult(List<String> created, List<String> updated, List<String> unchanged,
                           List<String> resolved, List<String> reopened) {
    public int openCount() {
      return created.size() + updated.size() + unchanged.size() + reopened.size();
    }
  }

  private static final Pattern HEADER = Pattern.compile(
      "^<!-- rs-triage id=(\\S+) status=(open|resolved) component=(\\S+) signature=(\\S*) -->$");

  private record Stored(String id, String status, String component, String signature, Path file) {}

  private final Path dir;

  public MarkdownTicketStore(Path dir) {
    this.dir = dir;
  }

  public SyncResult sync(List<Ticket> current, String runLabel) throws IOException {
    Files.createDirectories(dir);
    final Map<String, Stored> existing = load();
    final List<String> created = new ArrayList<>();
    final List<String> updated = new ArrayList<>();
    final List<String> unchanged = new ArrayList<>();
    final List<String> resolved = new ArrayList<>();
    final List<String> reopened = new ArrayList<>();
    for (Ticket t : current) {
      final String sig = t.signature();
      final Stored s = existing.remove(t.id());
      if (s == null) {
        created.add(t.id());
      } else if (s.status().equals("resolved")) {
        reopened.add(t.id());
      } else if (s.signature().equals(sig)) {
        unchanged.add(t.id());
        continue; // keep the file untouched
      } else {
        updated.add(t.id());
      }
      write(t, sig, runLabel);
    }
    for (Stored s : existing.values()) {
      if (s.status().equals("open")) {
        final String body = Files.readString(s.file(), StandardCharsets.UTF_8);
        final String header = header(s.id(), "resolved", s.component(), s.signature());
        final String rest = body.substring(body.indexOf('\n') + 1);
        Files.writeString(s.file(), header + "\n" + rest
            + "\n**Resolved** in " + runLabel + ": no failures in this component.\n",
            StandardCharsets.UTF_8);
        resolved.add(s.id());
      }
    }
    return new SyncResult(created, updated, unchanged, resolved, reopened);
  }

  private Map<String, Stored> load() throws IOException {
    final Map<String, Stored> out = new HashMap<>();
    try (Stream<Path> files = Files.list(dir)) {
      for (Path p : files.filter(f -> f.getFileName().toString().endsWith(".md")).toList()) {
        final String first;
        try (Stream<String> lines = Files.lines(p, StandardCharsets.UTF_8)) {
          first = lines.findFirst().orElse("");
        }
        final Matcher m = HEADER.matcher(first);
        if (m.matches()) {
          out.put(m.group(1), new Stored(m.group(1), m.group(2), m.group(3), m.group(4), p));
        }
      }
    }
    return out;
  }

  private void write(Ticket t, String sig, String runLabel) throws IOException {
    final StringBuilder b = new StringBuilder();
    b.append(header(t.id(), "open", t.component(), sig)).append('\n');
    b.append("# ").append(t.id()).append(' ').append(t.title()).append("\n\n");
    b.append("- component: `").append(t.component()).append("`\n");
    b.append("- severity: ").append(t.severity().name().toLowerCase(java.util.Locale.ROOT)).append('\n');
    b.append("- last seen: ").append(runLabel).append("\n\n");
    b.append("| case | report | status | message |\n|---|---|---|---|\n");
    for (Outcome o : t.failures()) {
      b.append("| `").append(o.name()).append("` | ").append(o.source()).append(" | ")
          .append(o.status().name().toLowerCase(java.util.Locale.ROOT)).append('/')
          .append(o.severity().name().toLowerCase(java.util.Locale.ROOT)).append(" | ")
          .append(cell(o.message())).append(" |\n");
    }
    for (Outcome o : t.failures()) {
      if (!o.details().isEmpty()) {
        b.append("\n<details><summary>").append(o.name()).append("</summary>\n\n```\n")
            .append(o.details().length() > 4000 ? o.details().substring(0, 4000) + "\n…" : o.details())
            .append("\n```\n</details>\n");
      }
    }
    Files.writeString(dir.resolve(t.id() + ".md"), b.toString(), StandardCharsets.UTF_8);
  }

  private static String header(String id, String status, String component, String sig) {
    return "<!-- rs-triage id=" + id + " status=" + status + " component=" + component
        + " signature=" + sig + " -->";
  }

  private static String cell(String s) {
    return s.replace("|", "\\|").replace("\n", " ");
  }
}
