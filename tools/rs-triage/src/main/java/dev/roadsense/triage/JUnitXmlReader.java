package dev.roadsense.triage;

import java.io.IOException;
import java.io.InputStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import javax.xml.XMLConstants;
import javax.xml.parsers.DocumentBuilder;
import javax.xml.parsers.DocumentBuilderFactory;
import javax.xml.parsers.ParserConfigurationException;
import org.w3c.dom.Document;
import org.w3c.dom.Element;
import org.w3c.dom.Node;
import org.w3c.dom.NodeList;
import org.xml.sax.SAXException;

/**
 * Reads JUnit XML as written by CTest ({@code ctest --output-junit}, root {@code <testsuite>},
 * classname = "Suite.Test") and by rsverify (root {@code <testsuites>}, classname = component).
 */
public final class JUnitXmlReader {

  /** Malformed or unsupported report. */
  public static final class ReportException extends Exception {
    private static final long serialVersionUID = 1L;

    public ReportException(String message, Throwable cause) {
      super(message, cause);
    }
  }

  public List<Outcome> read(Path path) throws ReportException {
    try (InputStream in = Files.newInputStream(path)) {
      return read(in, path.getFileName().toString());
    } catch (IOException e) {
      throw new ReportException(path + ": " + e.getMessage(), e);
    }
  }

  public List<Outcome> read(InputStream in, String source) throws ReportException {
    final Document doc;
    try {
      doc = secureBuilder().parse(in);
    } catch (SAXException | IOException | ParserConfigurationException e) {
      throw new ReportException(source + ": not valid XML: " + e.getMessage(), e);
    }
    final Element root = doc.getDocumentElement();
    if (!root.getTagName().equals("testsuites") && !root.getTagName().equals("testsuite")) {
      throw new ReportException(source + ": root element is <" + root.getTagName()
          + ">, expected <testsuites> or <testsuite>", null);
    }
    final List<Outcome> out = new ArrayList<>();
    final NodeList cases = root.getElementsByTagName("testcase");
    for (int i = 0; i < cases.getLength(); i++) {
      out.add(toOutcome((Element) cases.item(i), source));
    }
    return out;
  }

  static String componentOf(String classname, String name) {
    if (classname.contains("/")) {
      return classname; // rsverify: classname is the owning component, e.g. geometry/deskew
    }
    final String full = classname.isEmpty() ? name : classname;
    final int dot = full.indexOf('.');
    return "cpp/" + (dot > 0 ? full.substring(0, dot) : full); // gtest suite
  }

  private static Outcome toOutcome(Element tc, String source) {
    final String name = tc.getAttribute("name");
    final String component = componentOf(tc.getAttribute("classname"), name);
    final Element failure = child(tc, "failure");
    final Element error = child(tc, "error");
    final Element problem = failure != null ? failure : error;
    Outcome.Status status = Outcome.Status.PASS;
    if (failure != null) {
      status = Outcome.Status.FAIL;
    } else if (error != null) {
      status = Outcome.Status.ERROR;
    } else if (child(tc, "skipped") != null || "notrun".equals(tc.getAttribute("status"))) {
      status = Outcome.Status.SKIPPED;
    }
    final Outcome.Severity severity =
        problem == null ? Outcome.Severity.ERROR : Outcome.Severity.parse(problem.getAttribute("type"));
    final String message = problem == null ? "" : problem.getAttribute("message");
    final String details = problem == null ? "" : problem.getTextContent().strip();
    return new Outcome(source, component, name, status, severity, message, details);
  }

  private static Element child(Element parent, String tag) {
    for (Node n = parent.getFirstChild(); n != null; n = n.getNextSibling()) {
      if (n instanceof Element e && e.getTagName().equals(tag)) {
        return e;
      }
    }
    return null;
  }

  /** No DTDs and no external entities: reports are untrusted input (XXE). */
  private static DocumentBuilder secureBuilder() throws ParserConfigurationException {
    final DocumentBuilderFactory f = DocumentBuilderFactory.newInstance();
    f.setFeature("http://apache.org/xml/features/disallow-doctype-decl", true);
    f.setFeature("http://xml.org/sax/features/external-general-entities", false);
    f.setFeature("http://xml.org/sax/features/external-parameter-entities", false);
    f.setAttribute(XMLConstants.ACCESS_EXTERNAL_DTD, "");
    f.setAttribute(XMLConstants.ACCESS_EXTERNAL_SCHEMA, "");
    f.setXIncludeAware(false);
    f.setExpandEntityReferences(false);
    final DocumentBuilder b = f.newDocumentBuilder();
    b.setErrorHandler(new org.xml.sax.helpers.DefaultHandler() {
      @Override
      public void fatalError(org.xml.sax.SAXParseException e) throws SAXException {
        throw e; // reported through ReportException, not printed to stderr
      }
    });
    return b;
  }
}
