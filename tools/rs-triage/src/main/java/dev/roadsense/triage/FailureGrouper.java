package dev.roadsense.triage;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;

/** Groups failed outcomes by component; a component's severity is its worst failure. */
public final class FailureGrouper {

  public List<Ticket> group(List<Outcome> outcomes) {
    final Map<String, List<Outcome>> byComponent = new TreeMap<>();
    for (Outcome o : outcomes) {
      if (o.failed()) {
        byComponent.computeIfAbsent(o.component(), k -> new ArrayList<>()).add(o);
      }
    }
    final List<Ticket> tickets = new ArrayList<>();
    byComponent.forEach((component, failures) -> {
      failures.sort(Comparator.comparing(Outcome::name));
      final boolean blocking = failures.stream().anyMatch(f -> f.severity() == Outcome.Severity.ERROR);
      tickets.add(new Ticket(Ticket.idFor(component), component,
          blocking ? Outcome.Severity.ERROR : Outcome.Severity.WARNING, failures));
    });
    tickets.sort(Comparator.comparing((Ticket t) -> t.severity() != Outcome.Severity.ERROR)
        .thenComparing(Ticket::component));
    return tickets;
  }
}
