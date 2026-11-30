# rsverify

This tool compares RoadSense results with limits set in TOML files. It saves the results
as JSON, JUnit XML and an HTML report.

It needs Python 3.11+ and uv. Run these commands from `tools/rsverify/`:

```bash
uv sync
uv run rsverify run --roadsense ../../build/release/apps/roadsense --stride 1 \
  --drive ../../tests/fixtures/synth_tiny/2030_01_01/2030_01_01_drive_0001_extract \
  --spec specs/synthetic_tiny.toml --out ../../build/rsverify
```
