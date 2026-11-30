"""Exercise CI failure handling with stub commands, without Docker or a compiler."""

import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


COMMAND = r'''#!/usr/bin/env bash
set -eu
command=$(basename "$0")
echo "$command" >> "$TRACE"
case "$command" in
  ctest)
    if [[ -z "${OMIT_REPORT:-}" ]]; then echo '<testsuites/>' > "${@: -1}"; fi
    exit "${CTEST_STATUS:-0}"
    ;;
  uv)
    args=("$@")
    for ((i=0; i<${#args[@]}; i++)); do
      case "${args[i]}" in
        --out)
          out=${args[i+1]}
          mkdir -p "$out"
          echo '<testsuites/>' > "$out/rsverify.junit.xml"
          ;;
        --junitxml=*) echo '<testsuites/>' > "${args[i]#*=}" ;;
      esac
    done
    ;;
  mvn)
    mkdir -p target/surefire-reports
    echo '<testsuites/>' > target/surefire-reports/TEST-example.xml
    ;;
  java) exit "${TRIAGE_STATUS:-0}" ;;
esac
'''


class CiTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        scripts = self.root / "scripts"
        scripts.mkdir()
        shutil.copyfile(Path(__file__).parents[1] / "scripts/ci.sh", scripts / "ci.sh")
        for name in ("lint.sh", "check_no_kitti_data.sh"):
            path = scripts / name
            path.write_text("#!/usr/bin/env bash\nexit 0\n")
            path.chmod(0o755)
        embedded = scripts / "embedded_ci.sh"
        embedded.write_text('''#!/usr/bin/env bash
set -eu
if [[ -n "${OMIT_FIRMWARE:-}" ]]; then exit 1; fi
for kind in clean faults; do
  mkdir -p "$1/rsverify-fw-synthetic-$kind"
  echo '<testsuites/>' > "$1/rsverify-fw-synthetic-$kind/rsverify.junit.xml"
done
''')
        embedded.chmod(0o755)
        bin_dir = self.root / "bin"
        bin_dir.mkdir()
        for name in ("cmake", "ctest", "uv", "mvn", "java"):
            path = bin_dir / name
            path.write_text(COMMAND)
            path.chmod(0o755)
        for tool in ("rsverify", "rs-triage"):
            (self.root / "tools" / tool).mkdir(parents=True)
        self.env = dict(os.environ, PATH=f"{bin_dir}:{os.environ['PATH']}", PRESET="release",
                        REPORTS=str(self.root / "reports"), TICKETS=str(self.root / "tickets"),
                        TRACE=str(self.root / "trace"), KITTI_RAW_DIR="")

    def run_ci(self, **env):
        return subprocess.run(
            ["bash", "scripts/ci.sh", "all"], cwd=self.root,
            env=dict(self.env, **env), capture_output=True, text=True, check=False
        )

    def test_success(self):
        result = self.run_ci()
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("java", (self.root / "trace").read_text().splitlines())

    def test_ctest_failure_reaches_triage_and_keeps_failure_status(self):
        result = self.run_ci(CTEST_STATUS="8")
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        commands = (self.root / "trace").read_text().splitlines()
        self.assertIn("java", commands)
        self.assertLess(commands.index("ctest"), commands.index("java"))

    def test_missing_firmware_report_does_not_resolve_tickets(self):
        tickets = self.root / "tickets"
        tickets.mkdir()
        existing = tickets / "existing.md"
        existing.write_text("open fault")
        result = self.run_ci(OMIT_FIRMWARE="1")
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertIn("missing report", result.stderr)
        self.assertNotIn("java", (self.root / "trace").read_text().splitlines())
        self.assertEqual(existing.read_text(), "open fault")


if __name__ == "__main__":
    unittest.main()
