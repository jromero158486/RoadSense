"""rsverify: checks the RoadSense C++ pipeline against a spec of expected results.

The C++ CLI (`roadsense metrics`) runs every stage on a drive and writes a JSON document;
rsverify evaluates the checks of a TOML spec on it, compares Google Benchmark timings with a
baseline, and writes a JSON, JUnit XML and HTML report.
"""

__version__ = "0.1.0"
