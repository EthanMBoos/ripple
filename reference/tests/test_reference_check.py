import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import reference_check as check
from tests.fixtures import scenario
from tests.test_compare import write_ripple_run, write_run


class ReferenceCheckTests(unittest.TestCase):
    def test_check_directories_are_numbered_and_never_reused(self):
        with tempfile.TemporaryDirectory() as directory:
            runs = Path(directory).resolve() / "runs"
            with patch.object(check, "RUNS", runs):
                self.assertEqual(check.allocate_output(None), runs / "reference-check000")
                (runs / "reference-check002").mkdir()
                self.assertEqual(check.allocate_output(None), runs / "reference-check001")
                self.assertEqual(check.allocate_output(None), runs / "reference-check003")
            explicit = Path(directory).resolve() / "nested/named"
            self.assertEqual(check.allocate_output(explicit), explicit)
            with self.assertRaises(FileExistsError):
                check.allocate_output(explicit)

    def test_matrix_cases_have_unique_ids_and_existing_missions(self):
        cases = check.comparison_missions()
        self.assertEqual(len({case for case, _, _ in cases}), len(cases))
        for _, path, label in cases:
            self.assertTrue((check.ROOT / "missions" / path).is_file(), path)
            self.assertTrue(label)

    def test_cpp_input_is_written_from_the_scenario_and_forced_headless_and_serial(self):
        with tempfile.TemporaryDirectory() as directory:
            inputs = Path(directory)
            (inputs / "input.yaml").write_text("the mission Ripple ran")
            metadata = check.prepare_mission(inputs, scenario())
            root = ET.parse(inputs / "effective.xml").getroot()
            self.assertEqual(root.find("run").get("enable_gui"), "false")
            self.assertEqual(root.find("run").get("network_gui"), "false")
            self.assertEqual(root.find("run").get("motion_multiplier"), "1")
            self.assertEqual(root.findtext("seed"), "12345")
            self.assertEqual(root.findtext("entity/x"), "23.0")
            self.assertEqual(root.find("entity/autonomy").get("speed"), "27")
            self.assertEqual(root.findtext("multi_threaded"), "false")
            self.assertEqual(root.findtext("log_dir"), "/run/logs")
            self.assertEqual(root.findtext("create_latest_dir"), "false")
            # input.xml is what was written; only effective.xml carries the overrides.
            self.assertIsNone(ET.parse(inputs / "input.xml").getroot().find("log_dir"))
            self.assertEqual(metadata["input_sha256"], check.sha256(inputs / "input.yaml"))
            self.assertEqual(metadata["xml_sha256"], check.sha256(inputs / "input.xml"))

    def test_missing_output_is_not_a_successful_comparison(self):
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            with self.assertRaises(FileNotFoundError):
                check.same_outputs(directory, directory)

    def test_matching_frames_do_not_certify_an_empty_trace(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            cpp, rust = root / "cpp", root / "rust"
            cpp_trace = root / "trace.jsonl"
            write_run(cpp)
            output = {"kind": "output", "plugin": "Straight", "port": "desired_speed",
                      "value": 20.0}
            for has_traces in (False, True):
                with self.subTest(has_traces=has_traces):
                    cpp_trace.write_text(json.dumps({**output, "t": 0.1, "id": 1}) + "\n"
                                         if has_traces else "")
                    write_ripple_run(rust, outputs=(
                        {**output, "time_s": 0.1, "entity_id": 1},
                    ) if has_traces else ())
                    result = check.compare_case(cpp, cpp_trace, rust, rust, None)
                    self.assertTrue(result["comparison"]["passed"])
                    self.assertEqual(result["summary_agreement"], "agree")
                    self.assertEqual(result["trace_comparison"]["passed"], has_traces)

    def test_event_difference_is_not_hidden_by_matching_frames(self):
        with tempfile.TemporaryDirectory() as directory:
            left, right = Path(directory) / "left", Path(directory) / "right"
            left.mkdir()
            right.mkdir()
            def saved(path):
                channels = {topic: [b"same"] for topic in check.OUTPUT_CHANNELS}
                if path == right:
                    channels["/events"] = [b"different"]
                return SimpleNamespace(channels=channels, scenario=scenario(), metadata={})
            with patch.object(check, "read_run", side_effect=saved):
                equal = check.same_outputs(left, right)
            self.assertFalse(equal["/events"])
            self.assertTrue(all(value for key, value in equal.items() if key != "/events"))

    def test_build_failure_writes_a_failed_report(self):
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            mission = directory / "mission.yaml"
            mission.write_text("format_version: 1")
            output = directory / "check"
            with patch.object(check, "capture", return_value="docker-test"), \
                 patch.object(check, "build_reference", side_effect=RuntimeError("build failed")):
                code = check.main(["--mission", str(mission), "--output", str(output)])
            self.assertEqual(code, 1)
            report = json.loads((output / "report.json").read_text())
            self.assertFalse(report["passed"])
            self.assertEqual(report["error"], "build failed")
            self.assertTrue(report["direct_cpp_event_stream_compared"])

    def fake_mission_run(self, cpp_frames=None):
        """Stand-in for the Docker and Cargo subprocesses in check_mission."""
        cpp_frames = cpp_frames or {}

        def fake_run(command, log, **kwargs):
            if command[0] == "docker":
                mount = next(argument for argument in command if argument.startswith("type=bind"))
                run = Path(mount.split(",")[1].removeprefix("source="))
                target = run / "logs/reference"
                target.mkdir(parents=True)
                (target / "frames.bin").write_bytes(cpp_frames.get(run.name, b"cpp frames"))
                (target / "summary.csv").write_text("cpp summary")
            else:
                target = Path(command[command.index("--output") + 1])
                target.mkdir()
                (target / "run.mcap").write_bytes(b"fixture")
                if "--headless" in command:
                    (target / "recording.rrd").write_bytes(b"recording fixture")
            return 0

        return fake_run

    def run_case(self, temporary, fake_run, comparison):
        directory = Path(temporary) / "case"
        mission = Path(temporary) / "mission.yaml"
        mission.write_text("format_version: 1")
        images = {"baseline": "baseline-image", "instrumented": "instrumented-image"}
        saved = SimpleNamespace(scenario=scenario(), metadata={},
                                channels={topic: [b"same"] for topic in check.OUTPUT_CHANNELS})
        with patch.object(check, "run_logged", side_effect=fake_run), \
             patch.object(check, "read_run", return_value=saved), \
             patch.object(check, "compare_case", return_value=comparison), \
             patch.object(check.subprocess, "run"):
            result = check.check_mission(SimpleNamespace(timeout=1), "case", mission,
                                         directory, images, Path("ripple"))
        return directory, result

    @staticmethod
    def comparison(frames=True, trace=True, summary="agree"):
        return {"comparison": {"passed": frames, "mismatch_count": 0 if frames else 3},
                "trace_comparison": {"passed": trace}, "summary_differences": [],
                "summary_agreement": summary, "pre_start_removed": []}

    def test_failed_cpp_comparison_retains_all_rust_checks(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory, result = self.run_case(temporary, self.fake_mission_run(),
                                              self.comparison(frames=False))
            self.assertFalse(result["passed"])
            self.assertEqual(result["comparison"]["mismatch_count"], 3)
            self.assertTrue(all(result["recording_equality"].values()))
            self.assertTrue(all(result["trace_equality"].values()))
            self.assertEqual(json.loads((directory / "result.json").read_text()), result)

    def test_unexplained_summary_or_trace_difference_fails_the_case(self):
        for comparison in (self.comparison(summary="unexplained"), self.comparison(trace=False)):
            with tempfile.TemporaryDirectory() as temporary:
                _, result = self.run_case(temporary, self.fake_mission_run(), comparison)
                self.assertFalse(result["passed"])
        with tempfile.TemporaryDirectory() as temporary:
            _, result = self.run_case(temporary, self.fake_mission_run(),
                                      self.comparison(summary="explained_by_scoring_rules"))
            self.assertTrue(result["passed"])

    def test_instrumentation_that_changes_cpp_output_fails_the_case(self):
        with tempfile.TemporaryDirectory() as temporary:
            fake = self.fake_mission_run({"cpp-traced": b"changed frames"})
            _, result = self.run_case(temporary, fake, self.comparison())
            self.assertEqual(result["cpp_non_interference"], {
                "traced": {"frames.bin": False, "summary.csv": True},
            })
            self.assertFalse(result["passed"])

    def test_failed_case_does_not_skip_the_rest_of_the_matrix(self):
        with tempfile.TemporaryDirectory() as temporary:
            missions = [Path(temporary) / name for name in ("first.yaml", "second.yaml")]
            for mission in missions:
                mission.write_text("format_version: 1")
            output = Path(temporary) / "check"
            cases = [{"passed": False}, {"passed": True}]
            with patch.object(check, "capture", return_value="docker-test"), \
                 patch.object(check, "build_reference", return_value={"image": "test-image"}), \
                 patch.object(check, "build_rust", return_value=(Path("ripple"), {})), \
                 patch.object(check, "check_mission", side_effect=cases) as run_case:
                code = check.main(["--mission", str(missions[0]), "--mission", str(missions[1]),
                                   "--output", str(output)])
            self.assertEqual(code, 1)
            self.assertEqual(run_case.call_count, 2)
            self.assertEqual(json.loads((output / "report.json").read_text())["cases"], cases)


if __name__ == "__main__":
    unittest.main()
