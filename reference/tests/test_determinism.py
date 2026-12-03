from collections.abc import Sequence
from contextlib import redirect_stdout
from functools import partial
import io
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import determinism
import project
from tests.test_compare import write_ripple_run


class DeterminismTests(unittest.TestCase):
    def run_checker(self, mission_name: str, stderr: str = "") -> tuple[int, str]:
        """Run the checker with a small mission inventory and fake simulator output."""
        def run_simulator(command: Sequence[str | Path], *, capture_output: bool,
                          text: bool, check: bool = False) -> subprocess.CompletedProcess[str]:
            if command[1] == "run":
                if Path(command[2]).name == "broken.yaml":
                    completed = subprocess.CompletedProcess(command, 7, "", stderr)
                    if check:
                        completed.check_returncode()
                    return completed
                target = Path(command[command.index("--output") + 1])
                write_ripple_run(target)
                if "--export-rrd" in command:
                    (target / "recording.rrd").write_bytes(b"recording")
            else:
                write_ripple_run(Path(command[3]))
            return subprocess.CompletedProcess(command, 0, "", "")

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            mission = root / mission_name
            mission.parent.mkdir(parents=True)
            mission.write_text("format_version: 1\n")
            output = root / "checker"
            with patch.object(determinism, "ROOT", root), \
                 patch.object(determinism, "missions", partial(project.missions, root)), \
                 patch.object(determinism, "build_cli", return_value=Path("ripple")), \
                 patch.object(determinism, "build_runner", return_value=Path("reference")), \
                 patch.object(determinism.subprocess, "run", side_effect=run_simulator), \
                 redirect_stdout(io.StringIO()):
                code = determinism.main(["--output", str(output)])
            return code, (output / "report.json").read_text()

    def test_plain_failure_fails_the_report_without_counting_its_unrun_trace(self) -> None:
        mission = "missions/broken.yaml"
        for stderr in ("invalid scenario\n", ""):
            with self.subTest(stderr=stderr):
                code, text = self.run_checker(mission, stderr)
                report = json.loads(text)
                results = {row["mission"]: row for row in report["results"]}
                failed = results[mission]
                self.assertEqual((code, report["passed"], report["missions_differing"],
                                  report["skipped"], report["traced_missions"]),
                                 (1, False, 1, [], 1))
                self.assertIs(failed["identical"], False)
                self.assertIs(failed["traced"], False)
                diagnostic = " ".join(failed["differences"])
                self.assertIn("plain", diagnostic)
                self.assertIn("7", diagnostic)
                if stderr:
                    self.assertIn(stderr.strip(), diagnostic)
                self.assertIs(results["traced contacts on 16 aircraft"]["traced"], True)

    def test_px4_mission_is_an_explicit_untraced_skip_for_the_stock_build(self) -> None:
        mission = "crates/px4/missions/rascal-sitl.yaml"
        code, text = self.run_checker(mission)
        report = json.loads(text)
        self.assertEqual((code, report["passed"], report["skipped"], report["traced_missions"]),
                         (0, True, [mission], 1))
        skipped = next(row for row in report["results"] if row["mission"] == mission)
        self.assertIsNone(skipped["identical"])
        self.assertIs(skipped["traced"], False)
        self.assertIn("--features px4", " ".join(skipped["differences"]))
