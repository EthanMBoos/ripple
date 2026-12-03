from pathlib import Path
import tempfile
import unittest

from ripple_learning import SpreadEnv
from ripple_learning.spread_env import MISSION


class NoisySpreadTests(unittest.TestCase):
    def test_first_observation_includes_noisy_teammate_offsets(self) -> None:
        mission = MISSION.read_text()
        noisy_mission = mission + "    sensors: {NoisyContacts: {position_bias_m: [1, 0, 0]}}\n"
        with tempfile.TemporaryDirectory() as directory:
            noisy_path = Path(directory) / "noisy-spread.yaml"
            noisy_path.write_text(noisy_mission)
            ideal, noisy = SpreadEnv(mission=MISSION), SpreadEnv(mission=noisy_path)

            ideal_observations, _ = ideal.reset(seed=7)
            noisy_observations, _ = noisy.reset(seed=7)

            teammate_start = 2 + 2 * noisy.landmark_count
            for agent in noisy.agents:
                ideal_east = ideal_observations[agent][teammate_start::2]
                noisy_east = noisy_observations[agent][teammate_start::2]
                self.assertEqual(len(noisy_east), 2)
                for ideal_offset, noisy_offset in zip(ideal_east, noisy_east, strict=True):
                    self.assertAlmostEqual(float(noisy_offset - ideal_offset), 1.0, places=5)
