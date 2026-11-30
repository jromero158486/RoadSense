package dev.roadsense.triage;

import java.util.Objects;

/** One test case or verification check from a JUnit XML report. */
public record Outcome(
    String source, String component, String name, Status status, Severity severity,
    String message, String details) {

  /** Result of the test case. */
  public enum Status { PASS, FAIL, ERROR, SKIPPED }

  /** Whether a failure blocks a release ({@code error}) or is only reported ({@code warning}). */
  public enum Severity {
    WARNING, ERROR;

    static Severity parse(String raw) {
      return "warning".equalsIgnoreCase(raw) ? WARNING : ERROR;
    }
  }

  public Outcome {
    Objects.requireNonNull(component, "component");
    Objects.requireNonNull(name, "name");
    Objects.requireNonNull(status, "status");
    Objects.requireNonNull(severity, "severity");
    message = message == null ? "" : message;
    details = details == null ? "" : details;
    source = source == null ? "" : source;
  }

  public boolean failed() {
    return status == Status.FAIL || status == Status.ERROR;
  }
}
