package dev.roadsense.triage;

import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.HexFormat;
import java.util.List;

/** One ticket per failing component; the id is stable so reruns update instead of duplicating. */
public record Ticket(String id, String component, Outcome.Severity severity, List<Outcome> failures) {

  public Ticket {
    failures = List.copyOf(failures);
  }

  public static String idFor(String component) {
    return "RS-" + hash(component).substring(0, 8).toUpperCase(java.util.Locale.ROOT);
  }

  private static String hash(String text) {
    try {
      final byte[] h = MessageDigest.getInstance("SHA-256")
          .digest(text.getBytes(StandardCharsets.UTF_8));
      return HexFormat.of().formatHex(h);
    } catch (NoSuchAlgorithmException e) {
      throw new IllegalStateException("SHA-256 unavailable", e);
    }
  }

  public String title() {
    final String what = failures.size() == 1 ? failures.get(0).name() : failures.size() + " failures";
    return "[" + severity.name().toLowerCase(java.util.Locale.ROOT) + "] " + component + ": " + what;
  }

  /** Includes every failure field so changed diagnostics refresh the stored ticket. */
  public String signature() {
    final StringBuilder text = new StringBuilder(severity.name());
    for (Outcome o : failures) {
      for (String field : List.of(o.source(), o.component(), o.name(), o.status().name(),
          o.severity().name(), o.message(), o.details())) {
        text.append(field.length()).append(':').append(field);
      }
    }
    return hash(text.toString());
  }
}
