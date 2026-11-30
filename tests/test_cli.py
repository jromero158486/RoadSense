"""CLI contracts used by rsverify and the firmware scripts; standard library only."""

import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest


BINARY = Path(sys.argv.pop(1)).resolve()
DATE = Path(__file__).parent / "fixtures/synth_tiny/2030_01_01"
DRIVE = DATE / "2030_01_01_drive_0001_extract"


class CliTests(unittest.TestCase):
    def run_cli(self, *args):
        return subprocess.run(
            [str(BINARY), *map(str, args)], capture_output=True, text=True, check=False
        )

    def test_metrics_and_can_agree(self):
        metrics = self.run_cli("metrics", DRIVE, "--stride", "1")
        self.assertEqual(metrics.returncode, 0, metrics.stderr)
        doc = json.loads(metrics.stdout)
        self.assertEqual(doc["schema"], 1)
        self.assertTrue(doc["validation"]["extract"]["ok"])
        self.assertTrue(doc["sync"]["official"]["all_identical"])
        self.assertGreater(doc["player"]["frames_run"], 0)
        self.assertLessEqual(doc["player"]["max_sync_offset_ms"], 50)
        can = self.run_cli("can", DRIVE)
        self.assertEqual(can.returncode, 0, can.stderr)
        self.assertEqual(doc["can"], json.loads(can.stdout))

    def test_invalid_numbers_are_usage_errors(self):
        for command, option, values in (
            ("metrics", "--stride", ("", "0", "-1", "1x", "99999999999999999999999")),
            ("validate", "--stride", ("0", "-1", "1x")),
            ("can", "--seed", ("", "-1", "1x", "4294967296")),
        ):
            for value in values:
                with self.subTest(command=command, value=value):
                    result = self.run_cli(command, DRIVE, option, value)
                    self.assertEqual(result.returncode, 2, result.stdout + result.stderr)

    def test_json_round_trips_paths_with_quotes_and_unicode(self):
        with tempfile.TemporaryDirectory() as temp:
            date = Path(temp) / 'sensor "café"' / DATE.name
            shutil.copytree(DATE, date)
            drive = date / DRIVE.name
            result = self.run_cli("metrics", drive, "--stride", "1")
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(Path(json.loads(result.stdout)["extract_dir"]), drive)


if __name__ == "__main__":
    unittest.main()
