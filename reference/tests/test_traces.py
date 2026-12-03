from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import unittest

import traces


def belief(t, entity_id, x=0.0):
    return {"kind": "belief", "t": t, "id": entity_id, "p": [x, 0, 0], "v": [0, 0, 0],
            "q": [1, 0, 0, 0], "w": [0, 0, 0]}


def delivery(t, sender, receiver, topic="EntityGenerated", ids=None):
    record = {"kind": "delivery", "t": t, "network": "GlobalNetwork", "topic": topic,
              "from": sender, "to": receiver}
    if ids is not None:
        record["ids"] = ids
    return record


def output(t, entity_id, port, value):
    return {"kind": "output", "t": t, "id": entity_id, "plugin": "Straight",
            "port": port, "value": value}


class TraceComparisonTests(unittest.TestCase):
    def test_empty_trace_files_fail_the_standalone_check(self):
        with tempfile.TemporaryDirectory() as directory:
            reference = Path(directory) / "reference.jsonl"
            candidate = Path(directory) / "candidate.jsonl"
            for contents, expected_status in [("", 1), (json.dumps(belief(0, 1)), 0)]:
                with self.subTest(expected_status=expected_status):
                    reference.write_text(contents)
                    candidate.write_text(contents)
                    output = io.StringIO()
                    with redirect_stdout(output):
                        status = traces.main([str(reference), str(candidate)])
                    report = json.loads(output.getvalue())
                    self.assertEqual(status, expected_status)
                    self.assertEqual(report["passed"], expected_status == 0)

    def test_ripple_trace_conversion(self):
        state = {"position_world_m": [1, 2, 3],
                 "velocity_world_mps": [4, 5, 6],
                 "orientation_world_from_body": [1, 0, 0, 0],
                 "angular_velocity_world_radps": [7, 8, 9]}
        belief_record = {"kind": "belief", "time_s": 0.1, "entity_id": 3,
                         "team_id": 2, "state": state, "tracks": []}
        self.assertEqual(traces.ripple_to_comparison(belief_record),
                         {"kind": "belief", "t": 0.1, "id": 3, "team": 2,
                          "p": [1, 2, 3], "v": [4, 5, 6],
                          "q": [1, 0, 0, 0], "w": [7, 8, 9]})
        delivery_record = {"kind": "scheduled_delivery", "time_s": 0.1,
                           "network": "LocalNetwork", "topic": "WaypointList",
                           "sender": {"entity_id": 3,
                                      "plugin": "autonomy/SomeAutonomy:0"},
                           "receiver": {"entity_id": 4,
                                        "plugin": "sensor/NoisyContacts:1"},
                           "deliver_at_s": 0.2, "entity_ids": [3],
                           "payload": {"waypoints": []}}
        self.assertEqual(traces.ripple_to_comparison(delivery_record),
                         {"kind": "scheduled_delivery", "t": 0.1,
                          "network": "LocalNetwork", "topic": "WaypointList",
                          "from": [3, "SomeAutonomy"],
                          "to": [4, "NoisyContacts1"],
                          "deliver_at": 0.2, "ids": [3]})
        self.assertEqual(traces.comparison_endpoint(
            {"entity_id": None, "plugin": "SimControl"}), [None, "SimControl"])

    def base(self):
        return [belief(0.0, 1), belief(0.0, 2),
                delivery(0.0, [0, "SimControl"], [0, "Metrics"], ids=[1]),
                delivery(0.0, [0, "SimControl"], [0, "Metrics"], ids=[2]),
                output(0.0, 1, "desired_speed", 20.0)]

    def test_identical_traces_pass_and_world_parents_normalize(self):
        rust = self.base()
        for record in rust:
            for key in ("from", "to"):
                if key in record:
                    record[key] = [None, record[key][1]]  # Rust has no world parent.
        result = traces.compare_traces(self.base(), rust)
        self.assertTrue(result.passed, result.first_mismatches)
        self.assertEqual((result.deliveries, result.beliefs, result.outputs), (2, 2, 1))

    def test_delivery_order_content_and_missing_groups_fail(self):
        swapped = self.base()
        swapped[2], swapped[3] = swapped[3], swapped[2]
        result = traces.compare_traces(self.base(), swapped)
        self.assertFalse(result.passed)
        self.assertIn("order only", result.first_mismatches[0])

        wrong_payload = self.base()
        wrong_payload[3]["ids"] = [3]
        self.assertIn("content", traces.compare_traces(self.base(), wrong_payload)
                      .first_mismatches[0])

        missing = self.base()[:2] + self.base()[4:]
        result = traces.compare_traces(self.base(), missing)
        self.assertEqual(result.mismatch_count, 1)
        self.assertIn("only in reference", result.first_mismatches[0])

    def test_value_tolerances_and_missing_outputs(self):
        moved = self.base()
        moved[0] = belief(0.0, 1, x=0.5)
        moved[4] = output(0.0, 1, "desired_speed", 20.0 + 1e-3)
        moved.append(output(0.0, 1, "desired_heading", 0.0))
        result = traces.compare_traces(self.base(), moved)
        self.assertEqual(result.max_belief_position_error_m, 0.5)
        self.assertAlmostEqual(result.max_output_error, 1e-3)
        self.assertEqual(result.max_output_error_port, "Straight.desired_speed")
        self.assertEqual(result.mismatch_count, 3)

    def test_a_heading_a_full_turn_apart_matches_and_a_speed_does_not(self):
        # A heading that wrapped to 2*pi on one side and 0 on the other.
        reference = self.base() + [output(0.0, 1, "desired_heading", 0.0)]
        wrapped = self.base() + [output(0.0, 1, "desired_heading", traces.TAU)]
        result = traces.compare_traces(reference, wrapped)
        self.assertEqual(result.max_output_error, 0.0)
        self.assertTrue(result.passed)
        speed = self.base()
        speed[4] = output(0.0, 1, "desired_speed", 20.0 + traces.TAU)
        self.assertFalse(traces.compare_traces(self.base(), speed).passed)

    def test_cpp_publications_pair_with_rust_readings(self):
        def states(x, ids, cov=None):
            states = [{"id": i, "p": [x, 0, 0], "v": [0, 0, 0], "q": [1, 0, 0, 0],
                       "w": [0, 0, 0]} for i in ids]
            for state in states:
                if cov is not None:
                    state["cov"] = [cov, 0, 0, 0, cov, 0, 0, 0, cov]
            return states
        sensor = [1, "NoisyContacts0"]

        def publication(x=0.0, ids=(2,)):
            return {"kind": "publication", "t": 0.0, "topic": "ContactsWithCovariances",
                    "from": sensor, "states": states(x, ids, cov=5.0)}

        def reading(x=0.0, ids=(2,)):
            return {"kind": "reading", "t": 0.0, "from": sensor, "states": states(x, ids)}
        # C++ also delivers its publication to Straight; Rust has no such message.
        cpp = self.base() + [publication(), delivery(0.0, sensor, [1, "Straight"],
                                                     topic="ContactsWithCovariances")]
        result = traces.compare_traces(cpp, self.base() + [reading()])
        self.assertTrue(result.passed, result.first_mismatches)
        self.assertEqual((result.sensor_states, result.skipped_sensor_deliveries), (1, 1))
        moved = traces.compare_traces(cpp, self.base() + [reading(x=0.5)])
        self.assertEqual(moved.max_payload_position_error_m, 0.5)
        self.assertFalse(moved.passed)
        self.assertIn("contact IDs differ", traces.compare_traces(
            cpp, self.base() + [reading(ids=(3,))]).first_mismatches[0])
        self.assertIn("only in reference", traces.compare_traces(
            cpp, self.base()).first_mismatches[0])

    def test_nonfinite_strings_decode_and_matching_nan_outputs_pass(self):
        self.assertTrue(traces.decode_numbers({"value": "NaN"})["value"] != 0)
        reference = self.base()[:4] + [output(0.0, 1, "desired_speed", float("nan"))]
        candidate = self.base()[:4] + [output(0.0, 1, "desired_speed", float("nan"))]
        self.assertTrue(traces.compare_traces(reference, candidate).passed)
        candidate[4] = output(0.0, 1, "desired_speed", 20.0)
        self.assertFalse(traces.compare_traces(reference, candidate).passed)

    def test_invalid_records_are_errors(self):
        with self.assertRaises(ValueError):
            traces.compare_traces([{"kind": "mystery", "t": 0}], [])
        # Two same-named plugins are compared in chain order, not rejected.
        pair = [output(0.0, 1, "x", 1.0), output(0.0, 1, "x", 2.0)]
        self.assertTrue(traces.compare_traces(pair, list(pair)).passed)
        self.assertFalse(traces.compare_traces(pair, pair[::-1]).passed)


if __name__ == "__main__":
    unittest.main()
